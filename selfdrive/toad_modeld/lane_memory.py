"""Keep one running picture of the lane and weigh every measurement into it.

Each camera frame both markings vote for the lane center in proportion to
their probability and precision. A marking that fades counts for less. The
remembered lane width lets the other marking carry the center alone. A
marking that jumps from the predicted lane loses its vote for that frame.
"""
from collections import deque
from math import hypot, isfinite
from statistics import median

from openpilot.selfdrive.toad_modeld.path_recovery import LaneGeometry
from openpilot.selfdrive.toad_modeld.single_line_clearance import EDGE_RESERVE_M, EDGE_STD_MULTIPLIER, HALF_BODY_M, samples

CAMERA_M = .04


def ramp(x, a, b):
  """0 at a, 1 at b. a may be larger than b."""
  return min(1., max(0., (x-a)/(b-a)))


def _quadratic(values, length):
  return sum(w*y for w, y in zip((2., -1., -2., -1., 2.), values))/(.875*length**2)


class LaneMemory:
  START = 5           # consecutive agreeing camera frames before steering
  COAST_S = 1.2       # longest prediction without a usable marking
  SPLIT_COAST_S = .60  # the same while one marking leaves the lane
  WIDTH_S = 3.        # time constant of the remembered width
  KEEP_S = 30.        # how long a measured width stays usable

  def __init__(self, *, confidence_floor=.60):
    self.confidence_floor = confidence_floor
    self.width = self.width_at = None
    self.width_frames = 0
    self.ambiguous = False
    self.forget()

  def forget(self):
    """Drop the position. The lane width outlasts an interruption."""
    self.frame = self.stamp = self.seen_at = None
    self.trust = self.balance = 0.
    self.side = 0
    self.reason = 'starting'
    self.pair = None
    # A wide-lane prompt can interrupt measurements. A gap removes
    # permission to follow a side, but cannot resolve a disputed width.
    self.left_out = None
    self.settled = deque(maxlen=20)
    self.edge_stds = deque(maxlen=5)
    self.recent = deque(maxlen=8)
    self.single_arc_errors = deque(maxlen=self.recent.maxlen)

  def update(self, model, speed, stamp, predicted, typical):
    """Add one camera frame. predicted is the tracked (offset, slope), or None before tracking."""
    if model.frameId == self.frame and stamp == self.stamp:
      return
    if self.frame is not None and not (0 < model.frameId-self.frame <= 3 and .01 <= stamp-self.stamp <= .16):
      self.forget()
    self.frame, self.stamp = model.frameId, stamp
    try:
      fit = self._measure(model, speed, stamp, predicted, typical)
    except (IndexError, TypeError, ValueError, AttributeError, OverflowError):
      fit, self.reason = None, 'invalid_geometry'
    if fit is None:
      self.single_arc_errors.clear()
      if self.reason != 'ambiguous_width':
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
    self.left_out = moved
    self.width = width
    self.settled.clear()

  def _returned(self, measured, opening, votes, lines, model, reach):
    # Both markings must support a return on distinct camera frames.
    # Beyond the width envelope this is still a split, not a wider lane.
    if min(votes) < .30 or opening > .12 or not 2.6 <= measured < 4.4:
      self.settled.clear()
      return False

    # An exit can run parallel to the through lane before it peels away.
    # A stable wider gap alone must never steer us toward that line.
    # Relearn a wider lane only when already centered and aligned with
    # the planned path. Otherwise yield to Model until the ambiguity clears.
    return_band = .07
    near = .5*(lines[0][0]+lines[1][0])
    ordinary = min(3.6, self.width+.30)
    # Smaller openings can be paused exits too. Check whether the
    # vehicle and the preview still follow the old half-width.
    steady = None
    if self.left_out is not None:
      half = (.5 if self.left_out else -.5)*self.width
      steady = lines[1-self.left_out]
    through = steady is not None and abs(steady[0]+half) <= return_band/2
    aligned = False
    check_pair = (measured > ordinary or self.ambiguous) and abs(near) <= .05
    if measured <= 4. and (check_pair or through):
      try:
        path = samples(model.position, (reach,))[0]+CAMERA_M
      except (AttributeError, ValueError, TypeError):
        # No preview evidence to authorize the new midpoint.
        pass
      else:
        aligned = check_pair and abs(.5*(lines[0][-1]+lines[1][-1])-path) <= .07
        through = through and abs(steady[-1]+half-path) <= .07
    self.settled.append((measured, aligned, through))
    widths = [w for w, _, _ in self.settled]
    if len(widths) >= 3 and all(abs(w-self.width) <= return_band for w in widths[-3:]):
      return True
    if len(widths) == self.settled.maxlen and max(widths)-min(widths) <= .08:
      # A single noisy maximum cannot classify a settled corridor.
      width = median(widths)
      through_lane = sum(kept for _, _, kept in self.settled) > len(widths)/2
      if not self.ambiguous and width <= ordinary and (width <= self.width+.12 or not through_lane):
        return True
      # A dispute ends on the evidence that would have prevented it. Accept
      # the remembered width again, or a slightly wider pair once the path
      # stops following the old half-width. A paused exit still has both.
      if self.ambiguous and width <= min(ordinary, self.width+(.12 if through_lane else .20)):
        return True
      if max(widths) <= self.width or all(ok for _, ok, _ in self.settled):
        self.width = width
        self.width_frames = len(widths)
        return True
      self.ambiguous = True
    return False

  @property
  def ready(self):
    return len(self.recent) >= self.START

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
    if opening > .15 and min(votes) > .05:
      far = min(reach, float(model.position.x[-1]))
      path = samples(model.position, (0., far))
      drift = [abs((line[-1]-line[0])*far/reach-(path[1]-path[0])) for line in lines]
      moved = drift.index(max(drift))
      # The preview can remove a vote before the near-width history ever
      # sees a pair. Remember which line diverged while both are visible.
      if (self.left_out is None and not self.ambiguous and self.width is not None and stamp-self.width_at <= self.KEEP_S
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

    if self.left_out is not None or self.ambiguous:
      if self._returned(measured, opening, votes, lines, model, reach):
        self.left_out = None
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
        self.width_at = stamp

    known = self.width is not None and stamp-self.width_at <= self.KEEP_S
    width = self.width if known else typical
    # Two visible, parallel markings a lane apart outrank the memory. It
    # must never reject them for disagreeing with an older width.
    agree = min(votes) >= .30 and opening <= .15 and 2.6 <= measured <= 4.0
    if predicted is not None and not agree:
      # Judge a lone marking against the lane already being tracked.
      center = predicted[0]
      for i, sign in enumerate((1., -1.)):
        implied = lines[i][0]+sign*width/2.
        slack = .05 if known else .20
        votes[i] *= ramp(abs(implied-center), .32+slack, .14+slack)
    self.balance = min(votes)/max(votes) if max(votes) > 0. else 0.
    self.pair = (measured, .5*(lines[0][0]+lines[1][0])) if min(votes) >= .30 and fits > .5 else None

    # Learn the width only from two markings that hold their own.
    if self.pair is not None and opening <= .12 and 2.7 <= measured <= 3.9:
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
    # With two even votes the center is the measured midpoint. As one
    # fades, the remembered width takes over without a step.
    span_width = self.balance*measured+(1.-self.balance)*width
    half = .5*span_width
    if self.balance < .3:
      half = min(half, self._room(model, lines[side], side, ds, known))
      if half < HALF_BODY_M+.20:
        # The far side is measurably closed. End the lane at once.
        self.recent.clear()
        self.reason = 'no_room'
        return None
    total = sum(votes)
    center = [(votes[0]*(l+half)+votes[1]*(r-half))/total for l, r in zip(*lines)]
    q = _quadratic(center[:5], 10.)
    slope = sum((d-5.)*y for d, y in zip(near, center[:5]))/62.5 - 10.*q
    offset = sum(center[:5])/5. - 5.*slope - 37.5*q
    curve = 2.*q/hypot(1., slope)**3
    arc = 2.*_quadratic(center[5:10], span)/hypot(1., slope)**3
    bend = 4.*(center[10]-2.*center[11]+center[12])/reach**2
    if self.side and not known:
      # Without a measured width only move away from the paint.
      sign = 1. if side == 0 else -1.
      offset = sign*max(0., sign*offset)
    if not (all(map(isfinite, (offset, slope, curve, arc, bend))) and abs(offset) < .60 and abs(slope) <= .04):
      self.reason = 'off_lane'
      return None
    if max(abs(curve), abs(arc), abs(bend))*speed**2 > 1.0 or max(abs(arc), abs(bend)) > .006:
      self.reason = 'turn'
      return None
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

    self.reason = None
    return LaneGeometry(valid=True, lane_offset=offset, lane_width=measured if self.pair else span_width, confidence=min(1., self.trust),
                        max_line_std=min(stds) if self.side else max(stds), lane_slope=slope, lane_curvature=curve, road_curvature=arc,
                        min_width_m=min(widths[:10]), max_width_m=max(widths[:10]), condition=('single' if self.left_out is None else 'split') if self.side else 'consistent'), bend

  def _room(self, model, line, side, ds, known):
    """Half width that still leaves the body reserve at a measured far edge."""
    other = 1-side
    if len(getattr(model, 'roadEdges', ())) < 2 or len(getattr(model, 'roadEdgeStds', ())) < 2:
      return 2.1 if known else 0.
    std = float(model.roadEdgeStds[other])
    # A measured lane width outranks an uncertain edge. Without one, the
    # full uncertainty counts against the room.
    if known and not 0. <= std <= 1.:
      return 2.1
    if not 0. <= std < float('inf'):
      return 0.
    sign = 1. if side == 0 else -1.
    edge = [y+CAMERA_M for y in samples(model.roadEdges[other], ds[:5])]
    # The uncertainty of an edge jumps between frames, so one noisy frame
    # cannot decide. A moved edge or a clearly seen one counts at once.
    if self.edge_stds and self.edge_stds[-1][0] != side:
      self.edge_stds.clear()
    self.edge_stds.append((side, std))
    if std > .35:
      std = min(std, median(v for _, v in self.edge_stds))
    return min(sign*(e-y) for e, y in zip(edge, line)) - HALF_BODY_M - EDGE_RESERVE_M - EDGE_STD_MULTIPLIER*(min(std, .35) if known else std)
