"""Keep one running picture of the lane and weigh every measurement into it.

Each camera frame both markings vote for the lane center in proportion to
their probability and precision. A marking that fades counts for less. The
remembered lane width lets the other marking carry the center alone. A
marking that jumps from the predicted lane loses its vote for that frame.
"""
from collections import deque, namedtuple
from math import hypot, isfinite
from statistics import median

from openpilot.selfdrive.toad_modeld.path_recovery import LaneGeometry, lane_geometry
from openpilot.selfdrive.toad_modeld.single_line_clearance import EDGE_RESERVE_M, EDGE_STD_MULTIPLIER, HALF_BODY_M, samples

CAMERA_M = .04
WidthView = namedtuple('WidthView', 'stamp frame position width ahead preview_width centered pair bend')


def ramp(x, a, b):
  """0 at a, 1 at b. a may be larger than b."""
  return min(1., max(0., (x-a)/(b-a)))


def _quadratic(values, length):
  return sum(w*y for w, y in zip((2., -1., -2., -1., 2.), values))/(.875*length**2)


class LaneMemory:
  START = 5           # consecutive agreeing camera frames before steering
  MIN_HALF_M = HALF_BODY_M + .20
  COAST_S = 1.2       # longest prediction without a usable marking
  SPLIT_COAST_S = .60  # the same while one marking leaves the lane
  WIDTH_S = 3.        # time constant of the remembered width
  CLEARANCE_S = 12.   # the same for the planned distance to a lone marking
  SPREAD_M = (.25, .10)  # a lone marking leaving the path ahead, no vote and full vote
  CLEARANCE_BAND_M = .08  # tolerance around that distance
  KEEP_S = 30.        # how long a measured width stays usable
  OPEN_M = .12        # one-sided width growth that needs a split decision
  RETURN_M = .07      # agreement with the width before the opening
  FIRM_BEND = 1.6     # m/s², road bend followed on two precise, parallel markings

  def __init__(self, *, confidence_floor=.60):
    self.confidence_floor = confidence_floor
    self.width = self.width_at = None
    self.width_frames = 0
    self.left_out = None
    self.before_gap = self.pair = None
    self.departing = self.prior_lane = None
    self.ambiguous = False
    self.forget()

  @property
  def rechecking(self):
    """After a gap we have no permission to use either side."""
    return self.ambiguous and self.left_out is None

  @property
  def width_known(self):
    return self.width_at is not None and self.stamp is not None and 0. <= self.stamp-self.width_at <= self.KEEP_S

  @staticmethod
  def original_pair(history):
    # The timestamp belongs to the pair supplying the median, not to
    # the later frame where the split is detected.
    return sorted(list(history)[:5], key=lambda row: row[1])[2]

  def interrupt(self, history):
    """Save only the width evidence when an exclusion cuts a split short."""
    if self.frame is None:
      return
    if self.left_out is None and not self.ambiguous:
      # The width filter lags an established pair. Compare the first pair
      # after a gap with the measured width immediately before it.
      if self.pair is None or self.width_frames < self.START:
        return
      self.before_gap = self.pair[0], self.stamp
      if len(history) < 10:
        return
      stamp, width, _ = self.original_pair(history)
      # One stripe can already be leaving before the five-frame median
      # reaches the split threshold. Do not use a temporary dip as a lane.
      growth = self.pair[0] - width
      shift = self.pair[1] - median(row[2] for row in list(history)[:5])
      if not (2.7 <= width <= 3.9 and self.pair[0] > max(width, self.width)+self.OPEN_M
              and abs(abs(shift)-.5*growth) < .06):
        return
      self.width, self.width_at = width, stamp
      self.departing = int(shift > 0.)
      self.ambiguous = True
    self.forget()

  def forget(self):
    """Drop the position. The lane width outlasts an interruption."""
    # Only an independently learnable width can challenge a fresh pair.
    # A previously declared dispute survives even without a usable side.
    if self.left_out is not None and self.width_at is not None and 2.7 <= self.width <= 3.9:
      self.ambiguous = True
    if self.ambiguous:
      self.before_gap = None
    elif self.pair is not None:
      self.before_gap = self.pair[0], self.stamp
    self.frame = self.stamp = self.seen_at = None
    self.trust = self.balance = 0.
    self.position_support = 1.
    self.stripes = [None, None]  # last near position and lane estimate of each trusted marking
    self.clearances = [None, None]  # stamp, filtered distance to the planned path, count and spread ahead for each marking
    self.side = 0
    self.firm, self.firm_at = False, None
    self.reason = 'starting'
    self.pair = None
    # A wide-lane prompt can interrupt measurements. A gap removes
    # permission to follow a side, but cannot resolve a disputed width.
    self.left_out = None
    self.checking_pair = False
    self.return_supported = self.new_departure = None
    self.confirmation = deque(maxlen=40)
    self.settled = deque(maxlen=20)
    self.edge_stds = deque(maxlen=5)
    self.room_supported = True
    self.room_evidence = deque(maxlen=self.START)
    self.recent = deque(maxlen=8)
    self.split_since = None
    self.single_arc_errors = deque(maxlen=self.recent.maxlen)

  def update(self, model, speed, stamp, predicted, typical):
    """Add one camera frame. predicted is the tracked (offset, slope), or None before tracking."""
    if model.frameId == self.frame and stamp == self.stamp:
      return
    if self.frame is not None and not (0 < model.frameId-self.frame <= 3 and .01 <= stamp-self.stamp <= .16):
      self.forget()
    if self.width_at is not None and not 0. <= stamp-self.width_at <= self.KEEP_S:
      self.left_out = self.pair = self.before_gap = None
      self.width = self.width_at = None
      self.departing = self.prior_lane = None
      self.width_frames = 0
      self.ambiguous = False
      self.forget()
    if self.prior_lane is not None and not 0. <= stamp-self.prior_lane[2] <= self.KEEP_S:
      self.prior_lane = None
    self.frame, self.stamp = model.frameId, stamp
    self.position_support = 1.
    try:
      fit = self._measure(model, speed, stamp, predicted, typical)
    except (IndexError, TypeError, ValueError, AttributeError, OverflowError):
      fit, self.reason = None, 'invalid_geometry'
    if fit is None:
      self.single_arc_errors.clear()
      if self.reason != 'ambiguous_width':
        self.confirmation.clear()
        self.settled.clear()
      self.trust, self.pair = 0., None
      if predicted is None or not self.recent or stamp-self.seen_at > (self.COAST_S if self.left_out is None else self.SPLIT_COAST_S):
        self.recent.clear()
        return
      # Carry the last shape at the predicted position. The motion
      # estimate continues from the wheel until a marking returns.
      _, last, bend = self.recent[-1]
      fit = LaneGeometry(**{**last.__dict__, 'lane_offset': predicted[0], 'lane_slope': predicted[1], 'condition': 'coast'}), bend
    else:
      if predicted is None and self.recent and abs(fit[0].lane_offset-self.recent[-1][1].lane_offset) > .10:
        self.recent.clear()
      self.seen_at = stamp
    self.recent.append((stamp, *fit))

  def follow_steady(self, moved, width):
    """Stop listening to a marking that is leaving the lane."""
    self.single_arc_errors.clear()
    self.before_gap = None
    self.ambiguous = False
    # A renewed departure from the same lane can invalidate the new
    # measurement. A different side or an expired width cannot restore it.
    if self.prior_lane is not None and self.prior_lane[0] == moved and self.new_departure != moved:
      _, width, self.width_at = self.prior_lane
    self.prior_lane = self.new_departure = None
    self.confirmation.clear()
    self.split_since = self.stamp
    self.left_out = self.departing = moved
    self.width = width
    self.settled.clear()

  def _pair_supported(self, model, lines, reach, *, returning=False):
    # At the same road locations compare the proposed midpoint with
    # both centers still possible under the independently measured width.
    try:
      path = samples(model.position, (0., .5*reach, reach))
    except (AttributeError, IndexError, TypeError, ValueError):
      return False
    # The path can start at the car and converge toward the lane. For
    # the longer return test, require relative support at every point
    # and absolute agreement ahead. Fast acquisition needs both throughout.
    for i, (left, right, y) in enumerate(zip(lines[0][-3:], lines[1][-3:], path)):
      p = y+CAMERA_M
      error = abs(.5*(left+right)-p)
      old = min(abs(left+.5*self.width-p), abs(right-.5*self.width-p))
      if error+self.RETURN_M/2 >= old or ((not returning or i == 2) and error > self.RETURN_M):
        return False
    return True

  def _confirm_wider(self, model, speed, measured, opening, votes, lines, reach):
    """Verify a disputed midpoint against the preview and successive views of the road."""
    history = self.confirmation
    if self.left_out is None and not self.ambiguous:
      history.clear()
      return
    # Test the first usable view before the fallback can steer itself
    # toward an exit. Later alignment produced by that motion is circular.
    if self.rechecking and self.return_supported is None and min(votes) >= self.confidence_floor:
      self.return_supported = self._pair_supported(model, lines, reach, returning=True)
    separation = .5*(measured-self.width)
    if (min(votes) < self.confidence_floor or opening > self.OPEN_M or not 2.7 <= measured <= 4.
        or self.width_at is None or separation <= self.OPEN_M/2 or (self.rechecking and not self.return_supported)):
      history.clear()
      return
    try:
      path = samples(model.position, (reach,))[0]+CAMERA_M
    except (AttributeError, IndexError, TypeError, ValueError):
      history.clear()
      return
    left, right = lines[0][-1], lines[1][-1]
    error = abs(.5*(left+right)-path)
    old = min(abs(left+.5*self.width-path), abs(right-.5*self.width-path))
    if error > self.RETURN_M or error+self.RETURN_M/2 >= old:
      history.clear()
      return
    # Integrate distance only on adjacent camera views. Revisit the width
    # previously seen halfway to the preview with today's near measurement.
    dt = self.stamp-history[-1].stamp if history else 0.
    if history and (self.frame != history[-1].frame+1 or not .01 <= dt <= .10):
      history.clear()
    position = history[-1].position+dt*speed if history else 0.
    # When both views have remained centered, the actual pair fits from
    # the same publications can provide continuity on confirmation.
    centered = abs(.5*(lines[0][0]+lines[1][0])) <= .05
    pair, bend = None, None
    if centered and self.left_out is not None and self.recent:
      pair = lane_geometry(model, speed, confidence_floor=self.confidence_floor, lane_only=True, road_fit=True)
      center = [.5*(l+r) for l, r in zip(lines[0][-3:], lines[1][-3:])]
      bend = 4.*(center[0]-2.*center[1]+center[2])/reach**2
      if (not pair.valid or abs(pair.lane_slope) > .04 or max(abs(pair.road_curvature), abs(bend)) > .006
          or max(abs(pair.lane_curvature), abs(pair.road_curvature), abs(bend))*speed**2 > 1.):
        pair = None
    history.append(WidthView(self.stamp, self.frame, position, measured, position+.5*reach, lines[1][-2]-lines[0][-2],
                             centered, pair, bend))
    while len(history) > 1 and (max(row.width for row in history)-min(row.width for row in history) > .08):
      history.popleft()
    if len(history) < self.settled.maxlen or position < history[0].ahead:
      return
    seen = min(history, key=lambda row: abs(row.ahead-position))
    if abs(seen.preview_width-(lines[1][0]-lines[0][0])) > .08:
      return
    self.prior_lane = self.departing, self.width, self.width_at
    self.width, self.width_at = median(row.width for row in history), self.stamp
    self.width_frames = len(history)
    self.left_out = self.departing = None
    self.ambiguous = self.checking_pair = False
    self.settled.clear()
    if separation > .10:
      # Use either matched pairs throughout the history or a fresh fit.
      previous = list(history)[-self.recent.maxlen:-1]
      complete = (len(self.recent) == self.recent.maxlen and all(row.centered for row in list(history)[-self.settled.maxlen:])
                  and all(row.pair is not None and row.stamp == t for row, (t, _, _) in zip(previous, list(self.recent)[1:])))
      self.recent.clear()
      if complete:
        self.recent.extend((row.stamp, row.pair, row.bend) for row in previous)
    history.clear()

  def _check_gap(self, model, stamp, measured, opening, votes, lines, reach):
    # No observation during an exclusion can establish a new midpoint.
    # Keep this dispute separate from a continuously observed split. A
    # missing side cannot vote against the original through lane.
    if self.before_gap is not None and min(votes) >= .30:
      prior, prior_at = self.before_gap
      self.before_gap = None
      if (self.left_out is None and self.width_frames >= self.START and 2.7 <= prior <= 3.9 and
          0. < stamp-prior_at <= self.KEEP_S and measured > prior+self.OPEN_M):
        self.width, self.width_at = prior, prior_at
        self.ambiguous = True
        self.forget()
        self.frame, self.stamp = model.frameId, stamp
        # No opening was visible before this interruption. Test the
        # first observations before a biased fallback can move the car.
        self.checking_pair = True
        self.return_supported = self._pair_supported(model, lines, reach)
        self.departing = None
    if self.rechecking and self.checking_pair:
      if (min(votes) >= self.confidence_floor and opening <= .12 and 2.7 <= measured <= 3.9
          and measured > self.width+self.OPEN_M and self._pair_supported(model, lines, reach)):
        widths = [g.lane_width for _, g, _ in self.recent] + [measured]
        if max(widths)-min(widths) <= .08:
          if len(widths) >= self.START:
            self.width, self.width_frames = median(widths), len(widths)-1
            self.ambiguous = self.checking_pair = False
          return True
      self.checking_pair = False
      self.recent.clear()
    if self.rechecking:
      if min(votes) < .30 or opening > .12 or not 2.6 <= measured < 4.4 or measured > self.width+self.OPEN_M:
        self.settled.clear()
      else:
        self.settled.append((measured, False, False))
      widths_back = [w for w, _, _ in self.settled]
      settled = len(widths_back) == self.settled.maxlen and max(widths_back)-min(widths_back) <= .08
      if not widths_back or (abs(measured-self.width) > self.RETURN_M and not settled):
        self.recent.clear()
        self.reason = 'ambiguous_width'
        return False
      # Three fresh pairs can confirm the old width. Steering still
      # requires five valid observations before a new track is ready.
      if settled or (len(widths_back) >= 3 and all(abs(w-self.width) <= self.RETURN_M for w in widths_back[-3:])):
        self.ambiguous = False
        self.settled.clear()
    return True

  def _returned(self, measured, opening, votes, lines, model, reach):
    # Both markings must support a return on distinct camera frames.
    # Beyond the width envelope this is still a split, not a wider lane.
    if min(votes) < .30 or opening > .12 or not 2.6 <= measured < 4.4:
      self.settled.clear()
      return False

    # A clear return to the old lane and an independently supported
    # new center are separate decisions. A preview missing the old lane
    # alone never clears a dispute.
    return_band = self.RETURN_M
    ordinary = min(3.6, self.width+.30)
    half = (.5 if self.left_out else -.5)*self.width
    steady = lines[1-self.left_out]
    through = abs(steady[0]+half) <= return_band/2
    self.settled.append((measured, bool(self.confirmation), through))
    widths = [w for w, _, _ in self.settled]
    if len(widths) >= 3 and all(abs(w-self.width) <= return_band for w in widths[-3:]):
      return True
    if len(widths) == self.settled.maxlen and max(widths)-min(widths) <= .08:
      # A single noisy maximum cannot classify a settled corridor.
      width = median(widths)
      through_lane = sum(kept for _, _, kept in self.settled) > len(widths)/2
      if not self.ambiguous and width <= ordinary and (width <= self.width+.12 or not through_lane):
        return True
      if width <= min(ordinary, self.width+self.OPEN_M):
        return True
      self.ambiguous = True
    return False

  @property
  def ready(self):
    return len(self.recent) >= self.START and self.room_supported

  def _new_departure(self, model, lines, reach, probs, stds):
    # After a verified widening a *new* fork can leave the very same
    # stripe. Require positive support for its new half-width along the
    # continuing line before discarding the older measurement.
    if (self.prior_lane is None or min(probs) < self.confidence_floor or max(stds) > .20
        or lines[1][-1]-lines[0][-1] <= self.width+self.OPEN_M):
      return None
    try:
      path = samples(model.position, (reach,))[0]+CAMERA_M
    except (AttributeError, IndexError, TypeError, ValueError):
      return None
    errors = [abs(line[-1]+sign*.5*self.width-path) for line, sign in zip(lines, (1., -1.))]
    steady = int(errors[1] < errors[0])
    sign = 1. if steady == 0 else -1.
    prior_error = abs(lines[steady][-1]+sign*.5*self.prior_lane[1]-path)
    if errors[steady] <= self.RETURN_M and errors[steady]+self.RETURN_M/2 < min(errors[1-steady], prior_error):
      return 1-steady
    return None

  def _position_support(self, model, lines, reach, probs, stds):
    # A visible continuing stripe may have a poorly supported half-width.
    # Compare both centers from this image before removing either vote.
    if (self.left_out is None or self.width_at is None or self.ambiguous
        or min(probs) < self.confidence_floor or max(stds) > .20):
      return 1.
    left, right = lines
    if not 2.6 <= right[0]-left[0] <= 4.:
      return 1.
    half = (.5 if self.left_out else -.5)*self.width
    steady = lines[1-self.left_out]
    center, single = .5*(left[0]+right[0]), steady[0]+half
    # The center difference is half the change in width. Combine both
    # stripe errors with the return tolerance before calling it a conflict.
    uncertainty = hypot(self.RETURN_M, .5*hypot(*stds))
    if abs(center-single) <= 2*uncertainty or max(abs(center), abs(single)) >= .60:
      return 1.
    try:
      path = samples(model.position, (reach,))[0]+CAMERA_M
    except (AttributeError, IndexError, TypeError, ValueError):
      return 1.
    # Protect a through lane when its preview still follows the same
    # stripe. A genuine fork can produce a very large midpoint shift.
    through_error = abs(steady[-1]+half-path)
    pair_error = abs(.5*(left[-1]+right[-1])-path)
    conflict = ramp(through_error-pair_error, .5*self.RETURN_M, 2*self.RETURN_M)
    # On a curve both centers can lie on the same side while asking
    # for very different amounts of correction. Use their separation.
    conflict *= ramp(abs(center-single), 2*uncertainty, 3*uncertainty)
    precision = min(probs)*ramp(max(stds), .35, .15)
    age = (self.stamp-self.width_at)/self.KEEP_S
    scale = self.RETURN_M*precision*(1.-age)
    # Retain the correction both estimates warrant. On opposite sides
    # of the car the two estimates have no common position correction.
    shared = ramp(min(abs(center), abs(single)), 0., self.RETURN_M) if center*single > 0. else 0.
    return 1.-conflict*(1.-shared)*(1.-scale/hypot(scale, center-single))

  def _firm_pair(self, stamp, speed, lines, reach, opening, probs, stds, curve, arc, bend):
    """Two precise, parallel boundaries that bend together support a firmer turn.

    One stripe, a split or a remembered width keeps the ordinary limit.
    An established pair may lose some precision before it is withdrawn, so
    paint noise at the threshold cannot switch the steering back and forth.
    """
    held = self.firm_at is not None and 0. <= stamp-self.firm_at <= .20
    prob, std, spread, apart = (.80, .25, .20, 1.) if held else (.90, .12, .15, .35)
    scale = speed**2
    bends = [4.*(line[10]-2.*line[11]+line[12])/reach**2 for line in lines]
    firm = (speed >= 10. and self.side == 0 and self.left_out is None and self.pair is not None and not self.ambiguous
            and min(probs) >= max(prob, self.confidence_floor) and max(stds) <= std and opening <= spread
            and abs(bends[0]-bends[1])*scale <= apart and arc*bend > 0. and abs(arc-bend)*scale <= .50
            and max(abs(arc), abs(bend))*scale <= self.FIRM_BEND + (.15 if held else 0.)
            # The 10 m fit is short. A centimetre of noise is a large turn
            # at speed, so allow it more spread about the two longer fits.
            and abs(curve)*scale <= self.FIRM_BEND + .80)
    self.firm_at = stamp if firm else None
    return firm

  def _checked_bend(self, model, speed, lines, reach, bend, arc, curve, probs, stds):
    # The three-point bend weights its middle sample twice. At 32 m,
    # a 5 mm error there changes the acceleration by about .04 m/s².
    # Remove only a local outlier, after all raw turn limits have passed.
    scale = speed**2
    if (abs(bend)*scale <= .85 or max(abs(arc), abs(curve))*scale >= .85 or self.side or self.left_out is not None
        or min(probs) < max(.90, self.confidence_floor) or max(stds) > .12 or self.pair is None
        or not self.recent or self.recent[-1][1].condition != 'consistent'
        or not .01 <= self.stamp-self.recent[-1][0] <= .075):
      return bend
    # For each line estimate curvature from symmetric chords that omit
    # the suspect midpoint. Different spans must agree on a shallow arc.
    estimates = []
    for i, line in enumerate(lines, 1):
      first, _, last = line[-3:]
      a, b, c, d = samples(model.laneLines[i], (.125*reach, .25*reach, .75*reach, .875*reach))
      for u, y, z in ((.125, a, d), (.25, b, c)):
        k = (first+last-y-z-2*CAMERA_M)/(u*(1.-u)*reach**2)
        if k*bend <= 0. or abs(k)*scale >= .85:
          return bend
        estimates.append(k)
    if (max(estimates)-min(estimates))*scale > .025 or abs(median(estimates)-arc)*scale > .04:
      return bend
    return median(estimates)

  def _measure(self, model, speed, stamp, predicted, typical):
    probs, stds = [[float(v[i]) for i in (1, 2)] for v in (model.laneLineProbs, model.laneLineStds)]
    if not all(0. <= p <= 1. and 0. <= s < float('inf') for p, s in zip(probs, stds)):
      self.reason = 'invalid_geometry'
      return None
    if self.confidence_floor > .60 and max(probs) < self.confidence_floor:
      self.recent.clear()
      self.reason = 'confidence'
      return None
    near = (0., 2.5, 5., 7.5, 10.)
    span = min(25., max(10., .8*speed))
    reach = min(32., max(15., 1.25*speed))
    ds = (*near, *(span*i/4. for i in range(5)), 0., .5*reach, reach)
    lines = [[y+CAMERA_M for y in samples(model.laneLines[i], ds)] for i in (1, 2)]
    votes = [p*ramp(p, .25, .50)*ramp(s, .35, .15) for p, s in zip(probs, stds)]
    widths = [r-l for l, r in zip(*lines)]
    # Neither line is this lane's boundary when the gap is not a lane.
    fits = ramp(max(widths[:5]), 4.4, 4.0)*ramp(min(widths[:5]), 2.4, 2.7)
    measured = median(widths[:5])

    # A gap that opens ahead means one marking leaves the lane. The other
    # one continues with the road, so keep it and drop the first.
    opening = max(widths)-min(widths)
    self.new_departure = self._new_departure(model, lines, reach, probs, stds)
    if opening > .15 and min(votes) > .05:
      far = min(reach, float(model.position.x[-1]))
      path = samples(model.position, (0., far))
      drift = [abs((line[-1]-line[0])*far/reach-(path[1]-path[0])) for line in lines]
      moved = drift.index(max(drift))
      # The preview can remove a vote before the near-width history ever
      # sees a pair. Remember which line diverged while both are visible.
      if (self.left_out is None and not self.ambiguous and self.width_at is not None and stamp-self.width_at <= self.KEEP_S
          and self.width_frames >= self.START and abs(widths[0]-self.width) <= .12
          and min(probs) >= self.confidence_floor and max(stds) <= .20
          and widths[-1]-widths[0] > .15 and far == reach
          and drift[1-moved] <= .08 and drift[moved]-drift[1-moved] > .12):
        self.follow_steady(moved, self.width)
      votes[moved] *= ramp(opening, .35, .15)
      if min(drift) > .50:
        self.reason = 'both_diverge'
        return None

    # At the minimum, keep continuous weighting as paint fades. A higher
    # setting excludes each weaker vote, even when the other line is strong.
    if self.confidence_floor > .60:
      votes = [vote if p >= self.confidence_floor else 0. for p, vote in zip(probs, votes)]

    # With a short look ahead the path can still be crossing from the
    # car to the proposed center. Use up to two seconds to compare settled
    # lanes, within the road fit. Do not stretch the fork or room checks.
    proof, distance, spread = lines, reach, opening
    far = min(25., 2.*speed)
    if self.left_out is not None and speed >= 10. and far > reach:
      try:
        preview = [samples(line, (.5*far, far)) for line in (model.laneLines[1], model.laneLines[2], model.position)]
      except (AttributeError, IndexError, TypeError, ValueError):
        pass
      else:
        proof = [line[:-2]+[y+CAMERA_M for y in value] for line, value in zip(lines, preview[:2])]
        distance = far
        observed = widths+[r-l for l, r in zip(preview[0], preview[1])]
        spread = max(observed)-min(observed)
    if speed >= 10.:
      self.position_support = self._position_support(model, proof, distance, probs, stds)
    self._confirm_wider(model, speed, measured, spread, votes, proof, distance)
    if not self._check_gap(model, stamp, measured, opening, votes, lines, reach):
      return None
    if self.left_out is not None:
      if self._returned(measured, opening, votes, lines, model, reach):
        self.left_out = self.departing = None
        self.confirmation.clear()
        self.ambiguous = False
      elif self.ambiguous:
        # A known conflict is not missing paint. Do not coast or start a
        # fresh track from either boundary while the split is unresolved.
        self.side = 0
        self.recent.clear()
        self.reason = 'ambiguous_width'
        return None
      else:
        votes[self.left_out] = 0.

    known = self.width_at is not None and stamp-self.width_at <= self.KEEP_S
    width = self.width if known else typical
    # Two visible, parallel markings a lane apart outrank the memory. It
    # must never reject them for disagreeing with an older width.
    agree = min(votes) >= .30 and opening <= .15 and 2.6 <= measured <= 4.0
    halves = [width/2.]*2
    clearances = [None, None] if known else self._path_clearance(model, lines, reach, stamp)
    for i, row in enumerate(clearances):
      if row is not None:
        halves[i] = min(2.2, max(width/2., row[1]))
    if predicted is not None and not agree:
      # Judge a lone marking against the lane already being tracked.
      center = predicted[0]
      for i, sign in enumerate((1., -1.)):
        implied = lines[i][0]+sign*halves[i]
        error = abs(implied-center)
        if not known:
          # An assumed width only tells how close the paint may come. In a
          # wider lane the car is rightly further away, and the fit below
          # asks for no correction there. Compare that same position.
          if clearances[i] is None:
            error = abs(sign*max(0., sign*implied)-center)
          if self.stripes[i] is not None:
            # Other paint can satisfy that limit too. A stripe also has to
            # be where its last view and the car's motion since put it.
            y, then = self.stripes[i]
            error = max(error, abs(lines[i][0]-y-(center-then)))
        slack = .05 if known else .20
        votes[i] *= ramp(error, .32+slack, .14+slack)
    for i, row in enumerate(clearances):
      if row is not None and not agree:
        # A lone marking that spreads away from the planned path may be
        # leaving this lane. Its heading would pull the car along, so give
        # the difference back to the model. A car off its place sees the
        # path close in on the marking, which keeps the vote.
        votes[i] *= ramp(row[3], *self.SPREAD_M)
    self.balance = min(votes)/max(votes) if max(votes) > 0. else 0.
    self.pair = (measured, .5*(lines[0][0]+lines[1][0])) if min(votes) >= .30 and fits > .5 else None

    # Learn the width only from two markings that hold their own.
    if not self.rechecking and self.pair is not None and opening <= .12 and 2.7 <= measured <= 3.9:
      self.width_frames += 1
      if not known:
        self.width = measured
      share = max(.05/self.WIDTH_S, 1./self.width_frames if self.width_frames <= 20 else 0.)
      self.width += share*min(.15, max(-.15, measured-self.width))
      self.width_at = stamp
    elif not known:
      self.width_frames = 0

    self.trust = votes[0]+votes[1]-votes[0]*votes[1]
    if self.balance > .3:
      self.trust *= fits
    if self.trust < .15:
      self.reason = 'faint_lines'
      return None
    side = 0 if votes[0] >= votes[1] else 1
    self.side = 0 if self.balance >= .3 else side+1
    if not known:
      width = 2.*halves[side]
    # With two even votes the center is the measured midpoint. As one
    # fades, the remembered width takes over without a step.
    span_width = self.balance*measured+(1.-self.balance)*width
    half = .5*span_width
    reference_half = half
    ordinary = known and self.side != 0 and self.left_out is None
    if not ordinary:
      self.room_evidence.clear()
      self.room_supported = True
    if self.side:
      room, physical = self._room(model, lines[side], side, ds, known)
      half = min(half, room)
      if half < self.MIN_HALF_M:
        # A measured loss of clearance always ends the lane on this frame.
        self.room_evidence.clear()
        self.room_supported = False
        self.recent.clear()
        self.reason = 'no_room'
        return None
      if ordinary:
        reference_half = min(reference_half, physical)
        self._observe_room(stamp, half, half < reference_half)
    total = sum(votes)
    center = [(votes[0]*(l+half)+votes[1]*(r-half))/total for l, r in zip(*lines)]
    q = _quadratic(center[:5], 10.)
    slope = sum((d-5.)*y for d, y in zip(near, center[:5]))/62.5 - 10.*q
    offset = sum(center[:5])/5. - 5.*slope - 37.5*q
    curve = 2.*q/hypot(1., slope)**3
    arc = 2.*_quadratic(center[5:10], span)/hypot(1., slope)**3
    bend = 4.*(center[10]-2.*center[11]+center[12])/reach**2
    if self.side and not known:
      # Without a measured width always move away from paint closer than an
      # ordinary half lane. Beyond that the planned distance is an estimate.
      # Hold the car near it and leave its last few centimetres alone.
      sign = 1. if side == 0 else -1.
      away = max(0., sign*offset-half+min(half, .5*typical))
      if clearances[side] is None:
        offset = sign*away
      else:
        beyond = max(0., abs(offset)-self.CLEARANCE_BAND_M)
        offset = max(away, beyond) * sign if sign*offset > 0. else -sign*beyond
    if not (all(map(isfinite, (offset, slope, curve, arc, bend))) and abs(offset) < .60 and abs(slope) <= .04):
      self.reason = 'off_lane'
      return None
    self.firm = self._firm_pair(stamp, speed, lines, reach, opening, probs, stds, curve, arc, bend)
    if (max(abs(arc), abs(bend)) > .006 or
        not self.firm and max(abs(curve), abs(arc), abs(bend))*speed**2 > 1.0):
      self.reason = 'turn'
      return None
    if opening <= .08 and abs(bend)*speed**2 > .85:
      bend = self._checked_bend(model, speed, lines, reach, bend, arc, curve, probs, stds)
    if ordinary and half < reference_half:
      # The edge uncertainty limits movement toward the curb, but cannot
      # place us on the other side of the lane. The two fits differ by a
      # constant, so their slope and curvature agree. Keep their common
      # correction, including any shift required by the measured edge.
      shift = (reference_half-half)*(votes[0]-votes[1])/total
      reference = offset + shift
      # Give the stripe full weight only if its uncertainty also fits
      # in the room left above the hard clearance limit.
      if stds[side] > 0.:
        self.trust *= ramp(half-self.MIN_HALF_M, 0., EDGE_STD_MULTIPLIER*stds[side])
      offset = min(max(offset, min(0., reference)), max(0., reference))
    # A small bow in one stripe can reverse the short curvature fit.
    # Keep the new preview for the bend itself. Average just the difference
    # between the short and long fits on successive views of this stripe.
    history = self.single_arc_errors
    if not self.side or self.left_out is not None:
      history.clear()
    else:
      if history and (self.side != history[-1][0] or not 0. < stamp-history[-1][1] <= .10):
        history.clear()
      history.append((self.side, stamp, arc-bend))
      estimate = bend + sum(error for _, _, error in history)/len(history)
      # Never extrapolate past either curvature measured on this frame.
      arc = min(max(arc, bend), max(min(arc, bend), estimate))

    if (self.side and self.left_out is not None and self.side == 2-self.left_out
        and self.split_since is not None and probs[side] >= self.confidence_floor and stds[side] <= .20
        and speed >= 10. and abs(arc-bend)*speed**2 > .04):
      # Compare this road section with the same stripe farther ahead on
      # earlier images. A local bow distorts the short tangent and curvature
      # together. Use the chord only when its curvature repeats.
      at = stamp - .5*(reach-span)/speed
      aligned = []
      last = stamp
      for then, prior, preview in reversed(self.recent):
        if not .01 <= last-then <= .075:
          break
        last = then
        if then <= self.split_since or prior.condition != 'split' or stamp-then > .40:
          break
        if abs(then-at) <= .08:
          aligned.append(preview)
      if len(aligned) >= 2 and max(abs(old-bend) for old in aligned)*speed**2 < .04:
        tangent = (center[-1]-center[-3])/reach - .5*reach*bend
        if abs(tangent) <= .04 and abs(tangent-slope)*speed < .25:
          arc = min(max(arc, min(aligned+[bend])), max(aligned+[bend]))
          slope = tangent
    self.stripes = [(line[0], predicted[0] if predicted is not None else offset) if vote >= .15 else kept
                    for line, vote, kept in zip(lines, votes, self.stripes)]
    self.clearances = [row if vote >= .15 else kept for row, vote, kept in zip(clearances, votes, self.clearances)]
    self.reason = None
    return LaneGeometry(valid=True, lane_offset=offset, lane_width=measured if self.pair else span_width, confidence=min(1., self.trust),
                        max_line_std=min(stds) if self.side else max(stds), lane_slope=slope, lane_curvature=curve, road_curvature=arc,
                        min_width_m=min(widths[:10]), max_width_m=max(widths[:10]), condition=('single' if self.left_out is None else 'split') if self.side else 'consistent'), bend

  def _path_clearance(self, model, lines, reach, stamp):
    """How far the planned path runs from each marking ahead, filtered like the lane width.

    One marking fixes the car's position but not the middle of a lane whose
    width was never measured. The path supplies that distance slowly, so the
    marking still holds the car in place between frames.
    """
    try:
      start, path = [y+CAMERA_M for y in samples(model.position, (0., reach))]
    except (AttributeError, IndexError, TypeError, ValueError):
      return [None, None]
    rows = []
    for line, sign, last in zip(lines, (1., -1.), self.clearances):
      seen = sign*(path-line[-1])
      spread = seen-sign*(start-line[0])
      if last is None or not 0. < stamp-last[0] <= self.COAST_S:
        rows.append((stamp, seen, 1, spread))
      else:
        n = last[2]+1
        rows.append((stamp, last[1]+max(.05/self.CLEARANCE_S, 1./n if n <= 20 else 0.)*(seen-last[1]), n, spread))
    return rows

  def _observe_room(self, stamp, half, constrained):
    """Check the clearance in the same camera views that establish a new stripe."""
    established = self.ready
    views = self.room_evidence
    if views and (views[-1][0] != self.side or not .01 <= stamp-views[-1][1] <= .10):
      views.clear()
    views.append((self.side, stamp, half-self.MIN_HALF_M))
    self.room_supported = True
    if constrained and not established and len(views) == self.START:
      # Room that is opening up cannot invalidate a new measurement.
      # Every measured margin must cover the largest
      # contraction in these views. The hard veto still fires immediately.
      margins = [row[2] for row in views]
      loss = max(max(margins[:i])-margins[i] for i in range(1, len(margins)))
      self.room_supported = min(margins) >= loss

  def _room(self, model, line, side, ds, known):
    """Half-width limits with uncertainty and with the measured edge alone."""
    other = 1-side
    if len(getattr(model, 'roadEdges', ())) < 2 or len(getattr(model, 'roadEdgeStds', ())) < 2:
      return (2.1, 2.1) if known else (0., 0.)
    std = float(model.roadEdgeStds[other])
    # A measured lane width outranks an uncertain edge. Without one, the
    # full uncertainty counts against the room.
    if known and not 0. <= std <= 1.:
      return 2.1, 2.1
    if not 0. <= std < float('inf'):
      return 0., 0.
    sign = 1. if side == 0 else -1.
    edge = [y+CAMERA_M for y in samples(model.roadEdges[other], ds[:5])]
    # The uncertainty of an edge jumps between frames, so one noisy frame
    # cannot decide. A moved edge or a clearly seen one counts at once.
    if self.edge_stds and self.edge_stds[-1][0] != side:
      self.edge_stds.clear()
    self.edge_stds.append((side, std))
    if std > .35:
      std = min(std, median(v for _, v in self.edge_stds))
    physical = min(sign*(e-y) for e, y in zip(edge, line)) - HALF_BODY_M - EDGE_RESERVE_M
    return physical - EDGE_STD_MULTIPLIER*(min(std, .35) if known else std), physical
