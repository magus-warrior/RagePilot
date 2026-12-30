"""Select the lane measurement before Apex estimates motion.

A measured pair establishes width. A single continuing marking can supply a
target at half that width, never a width observation or a second real line.
"""
from collections import deque
from math import hypot
from statistics import median

from openpilot.selfdrive.toad_modeld.camry_lane_reference import _preview
from openpilot.selfdrive.toad_modeld.path_recovery import LaneGeometry, lane_geometry
from openpilot.selfdrive.toad_modeld.single_line_clearance import check_boundary, samples


def preview_growth(model, speed):
  # Compare the same two seconds of road in space and in time.
  far = min(32., 2.*speed)
  try:
    left, right = (samples(model.laneLines[i], (0., .25*far, .5*far, .75*far, far)) for i in (1, 2))
  except (ValueError, IndexError, TypeError, AttributeError):
    return None
  widths = [r-l for l, r in zip(left, right)]
  return widths[-1]-widths[0], max(widths)-min(widths)


def parallel_jitter(lane, history, model, speed, growth):
  # A moving car can make one edge appear stationary over two seconds.
  # Require reversals in both fitted edges and no spatial opening ahead.
  # Above 16 m/s a two-second camera history covers more road than
  # the 32 m preview. Use every overlapping view of the intervening
  # road and compare the near fits by angle over their actual length.
  highway = speed > 16.
  span = min(25., max(10., .8*speed))
  if not (lane.road_fit and lane.active and lane.weight == 1. and lane.hysteresis is None
          and 10. <= speed <= 35. and growth <= .17 and len(history) >= 38 and len(lane.frames) == 8
          and all(g.confidence >= (.90 if highway else .80) and g.max_line_std <= .10
                  and g.max_width_m-g.min_width_m <= (.004*span if highway else .05)
                  for _, g, _ in lane.frames)):
    return False
  if any(not .01 <= b[0]-a[0] <= .10 for a, b in zip(history, history[1:])):
    return False
  # A dip that has already aged out of the recent observations must
  # never mask a new sustained split.
  recent = [w for _, w, _ in history[-15:]]
  if not any(max(recent[:i])-recent[i] >= .03 for i in range(1, len(recent))):
    return False
  peak = [0., 0., 0.]
  reversal = [0., 0., 0.]
  for _, width, center in history:
    for i, value in enumerate((width, .5*width-center, .5*width+center)):
      peak[i] = max(peak[i], value)
      reversal[i] = max(reversal[i], peak[i]-value)
  if reversal[0] < .05 or min(reversal[1:]) < .03:
    return False
  # A real one-sided opening can also have noisy paint. Reject it when
  # earlier views of this stretch showed divergence, even if now parallel.
  previews = [span for stamp, span in lane.previews if stamp >= history[0][0]]
  if len(previews) != len(history) or None in previews:
    return False
  if highway:
    if not all(g.condition == 'consistent' and 2.7 <= g.min_width_m <= g.max_width_m <= 3.6
               for _, g, _ in lane.frames):
      return False
    # Fit the midpoint shift per metre of width change after removing
    # the car's lateral motion. If one marking departs, the midpoint
    # moves by half the width change. Keep that decision when one
    # marking accounts for at least 90 percent of the measured growth.
    motion = list(lane.travel_history)[-len(history):]
    if len(motion) != len(history) or any(t != row[0] for (t, _), row in zip(motion, history)):
      return False
    mean_width = sum(w for _, w, _ in history)/len(history)
    variance = sum((w-mean_width)**2 for _, w, _ in history)
    covariance = sum((w-mean_width)*(y-distance) for (_, w, y), (_, distance) in zip(history, motion))
    if not abs(covariance) < .40*variance:
      # The oldest five samples can all be in a temporary narrowing.
      # A previous normal width and the current width must agree.
      before = lane.before_widths
      if len(before) != 5 or history[-1][0]-before[0][0] > 2.30:
        return False
      original = median(w for _, w, _ in before)
      if (abs(original-median(w for _, w, _ in history[-5:])) > .03 or
          abs(original-median(w for _, w, _ in history[8:13])) > .03):
        return False
    # A true opening at the measured rate should be visible in the
    # preview before the car reaches it, even if parallel by now.
    expected = growth*min(1., 32./(speed*(history[-3][0]-history[2][0])))
    return (all(change <= .06 and spread <= .10 for change, spread in previews)
            and median(change for change, _ in previews) < .5*expected
            and median(spread for _, spread in previews) <= .05)
  current = preview_growth(model, speed)
  return (current is not None and current[1] <= .06 and median(p[1] for p in previews) <= .05
          and median(p[0] for p in previews[:10]) <= .5*growth)



def parallel_spread(lane, old, new, model, speed, g):
  # A small change in the midpoint can put a symmetric widening just
  # inside the one-sided test. Check each edge at the same timestamps.
  if not (lane.road_fit and lane.active and lane.weight == 1. and speed >= 10.
          and lane.hysteresis is None and len(lane.frames) == 8 and g.valid
          and g.confidence >= .90 and g.max_line_std <= .08 and g.max_width_m-g.min_width_m <= .05
          and all(g.confidence >= .90 and g.max_line_std <= .08 and g.max_width_m-g.min_width_m <= .05
                  for _, g, _ in lane.frames)):
    return False
  for sign in (-1., 1.):
    before = median(.5*w+sign*y for _, w, y in old)
    after = median(.5*w+sign*y for _, w, y in new)
    if after-before < .04:
      return False
  # Keep both lines only when the preview stays parallel too.
  far = min(32., 1.25*speed)
  left, right = (samples(model.laneLines[i], (.5*far, far)) for i in (1, 2))
  return (abs(right[0]-left[0]-g.lane_width) <= .04 and abs(right[1]-left[1]-g.lane_width) <= .02)


class ApexLines:
  def __init__(self):
    self.strength = deque(maxlen=5)
    self.pairs = deque(maxlen=8)
    self.counts = dict(midpoint=0, single=0, widening=0)
    self.reset()

  def reset(self):
    self.strength.clear()
    self.pairs.clear()
    self.frame = self.stamp = self.measurement = None
    self.source = self.reason = None
    self.side = 0
    self.width = self.learned = self.remembered = None

  def _select(self, model, speed, stamp, lane, g, floor):
    probs, stds = model.laneLineProbs, model.laneLineStds
    if not all(0. <= probs[i] <= 1. and 0. <= stds[i] < float('inf') for i in (1, 2)):
      return None
    self.strength.append(tuple(probs[i]-stds[i] for i in (1, 2)))
    # A fading marking can lose pair eligibility before its probability
    # falls to 50%. Use the minimum pair floor and the existing asymmetric
    # uncertainty limit. Raising the user floor cannot create a new single.
    weak = 1 if probs[1] < probs[2] else 2
    single = probs[weak] < .60 or (probs[weak] < .85 and stds[weak] > .27)
    if not self.side:
      if len(self.strength) < 5 or lane.weight < 1.:
        return None
      if len(lane.widths) < 20:
        # Eight good pairs restore the midpoint before another full width
        # history is available. Reuse the same side and original timestamp
        # only while every returning pair agrees with that measured width.
        if self.remembered is None or not single or self.remembered[0] != 3-weak:
          return None
        _, self.width, self.learned = self.remembered
      else:
        # Keep the measured section preceding a widening, not its moving edge.
        self.remembered = None
        history = list(lane.widths)
        base = [w for _, w, _ in history[:20]]
        if not (2.7 <= min(base) <= max(base) <= 3.60 and max(base)-min(base) <= .15
                and all(.01 <= b[0]-a[0] <= .10 for a, b in zip(history, history[1:]))):
          return None
        width = median(base)
        recent_width = median([w for _, w, _ in history[-2:]] + [g.lane_width])
        if not single and (not g.valid or g.lane_width-width <= .12 or recent_width-width <= .12):
          return None
        # Keep both measured markings on a precise parallel expansion.
        if not single:
          new = history[-4:] + [(stamp, g.lane_width, g.lane_offset)]
          if (parallel_spread(lane, history[:5], new, model, speed, g) or
              parallel_jitter(lane, history, model, speed, recent_width-width)):
            return None
        self.width, self.learned = width, history[19][0]
    if not 0. <= stamp-self.learned <= 10.:
      self.reason = 'width_expired'
      return None

    width = self.width
    # An opening across the forward view can be an exit. Never select a
    # branch from its probability, even when it is the brighter marking.
    ds = (0., 5., 10., min(32., max(15., 1.25*speed)))
    left, right = (samples(model.laneLines[i], ds) for i in (1, 2))
    widths = [r-l for l, r in zip(left, right)]
    if not (max(widths)-min(widths) <= .15 and min(widths) >= width-.15 and max(widths) <= 4.20
            and widths[-1]-widths[0] <= .06):
      self.reason = 'diverging'
      return None
    if not single and not g.valid:
      return None

    # Project each boundary back to the remembered center. A strong
    # marking leaving the established corridor cannot become the reference.
    errors = [abs(left[0]+.04+width/2.-lane.offset), abs(right[0]+.04-width/2.-lane.offset)]
    if self.side:
      side = self.side
    elif single:
      side = 3-weak
    else:
      quality = median(a-b for a, b in self.strength)
      closer = 1 if errors[0] < errors[1] else 2
      side = (1 if quality > 0. else 2) if abs(quality) >= .05 else closer
      if errors[side-1] > errors[2-side]+.025:
        side = closer
      if abs(quality) < .05 and abs(errors[0]-errors[1]) < .025:
        self.reason = 'ambiguous'
        return None
    if (probs[side] < max(.90, floor) or stds[side] > .16 or errors[side-1] > .08
        or (self.side and single and probs[side] <= .5)):
      self.reason = 'line_evidence'
      return None
    boundary, self.reason = check_boundary(model, speed, .04, width, confidence_floor=max(.90, floor), chosen_side=side)
    if boundary is None or boundary.partial:
      return None

    # Use the actual marking for heading, curvature and preview. The
    # remembered width translates its position by a constant only.
    line = model.laneLines[side]
    span = min(25., max(10., .8*speed))
    near = samples(line, [0., 2.5, 5., 7.5, 10.])
    far = samples(line, [span*i/4. for i in range(5)])
    def quadratic(values, length):
      return sum(w*y for w, y in zip((2., -1., -2., -1., 2.), values))/(.875*length**2)
    q = quadratic(near, 10.)
    slope = sum((i*2.5-5.)*y for i, y in enumerate(near))/62.5 - 10.*q
    offset = sum(near)/5. - 5.*slope - 37.5*q + .04 + boundary.direction*width*.5
    curve = 2.*q/hypot(1., slope)**3
    arc = 2.*quadratic(far, span)/hypot(1., slope)**3
    preview = samples(line, [0., ds[-1]*.5, ds[-1]])
    bend = 4.*(preview[0]-2.*preview[1]+preview[2])/ds[-1]**2
    if not (abs(offset) < .50 and abs(offset-lane.offset) <= .08 and abs(slope) <= .025 and
            max(abs(curve), abs(bend), abs(arc))*speed**2 <= .85 and max(abs(curve), abs(bend)) <= .004):
      self.reason = 'line_fit'
      return None
    self.side = side
    self.source = 'single' if single else self.source or 'widening'
    measurement = LaneGeometry(lane_offset=offset, lane_width=width, confidence=probs[side], max_line_std=stds[side],
                               lane_slope=slope, lane_curvature=curve, road_curvature=arc, condition=self.source)
    return measurement, bend

  def update(self, lane, model, speed, stamp, g, floor):
    if model.frameId == self.frame:
      return self.measurement if stamp == self.stamp else None
    if self.frame is not None and (model.frameId != self.frame+1 or not .01 <= stamp-self.stamp <= .10):
      self.reset()
      return None
    self.frame, self.stamp = model.frameId, stamp
    self.measurement = self.reason = None
    try:
      if self.remembered is not None and not self.side:
        _, width, learned = self.remembered
        if stamp-learned > 10. or (g.valid and max(abs(g.min_width_m-width), abs(g.max_width_m-width)) > .05):
          self.remembered = None
      if self.side:
        # Rebuild the ordinary history solely from fresh real pairs.
        pair = lane_geometry(model, speed, confidence_floor=floor, lane_only=True, road_fit=True)
        if (pair.valid and pair.clear_midpoint and pair.confidence >= .90 and pair.max_line_std <= .16
            and max(abs(pair.min_width_m-self.width), abs(pair.max_width_m-self.width)) <= .05
            and max(map(abs, pair.boundary_curvatures)) <= .004 and abs(pair.lane_curvature)*speed**2 <= .85
            and abs(pair.lane_offset-lane.offset) <= .08 and abs(pair.lane_slope) <= .025
            and min(map(abs, pair.near_lines)) >= 1.):
          preview = _preview(model, speed, pair)
          if preview is not None and abs(preview)*speed**2 <= .85:
            self.pairs.append((stamp, pair, preview))
          else:
            self.pairs.clear()
        else:
          self.pairs.clear()
        if len(self.pairs) == self.pairs.maxlen:
          lane.frames.clear()
          lane.frames.extend(list(self.pairs)[:-1])
          lane.good = len(lane.frames)
          if self.source == 'single':
            self.remembered = self.side, self.width, self.learned
          self.pairs.clear()
          self.side = 0
          self.source = self.width = self.learned = None
          return None
      self.measurement = self._select(model, speed, stamp, lane, g, floor)
    except (IndexError, TypeError, ValueError, AttributeError, OverflowError):
      self.reason = 'invalid_geometry'
    return self.measurement
