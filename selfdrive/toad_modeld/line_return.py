"""One bounded return toward an established marking in an asymmetric wide lane."""
from collections import deque
from math import isfinite
from statistics import median

from openpilot.selfdrive.toad_modeld.single_line_clearance import samples, TYPICAL_WIDTH_M


def _measure(model, speed, measured, held):
  """Positive distance and rate point away from the stronger marking."""
  lp, rp = model.laneLineProbs[1], model.laneLineProbs[2]
  sign = 1 if lp > rp else -1
  side = 1 if sign == 1 else 2
  strong, weak = (lp, rp) if sign == 1 else (rp, lp)
  if not ((.85 if held else .90) <= strong <= 1. and 0. <= weak <= .45
          and 0. <= model.laneLineStds[side] <= .20):
    return None
  xs = (0., 5., 10., 15.)
  paint = samples(model.laneLines[side], xs)
  other = samples(model.laneLines[3-side], xs)
  path = [0.] + samples(model.position, xs[1:])
  gaps = [sign*(y-p-.04) for y, p in zip(path, paint)]
  widths = [sign*(o-p) for p, o in zip(paint, other)]
  far = [w-g for w, g in zip(widths, gaps)]
  # Weak paint can veto a narrow corridor. Low probability on its own
  # never establishes a wide lane. Even a missing line needs road support.
  missing = weak <= .08
  if not (1.55 <= min(gaps) <= max(gaps) <= 2.20 and max(gaps)-min(gaps) <= .22
          and min(widths) >= 4.00 and max(widths) <= 4.8 and max(widths)-min(widths) <= .30
          and min(far) >= 2.10 and far[0] >= (2.15 if missing else 2.30)):
    return None
  near_std, far_std = model.roadEdgeStds[side-1], model.roadEdgeStds[2-side]
  if not (0. <= near_std <= 1.50 and 0. <= far_std <= 1.50):
    return None
  near_edge = samples(model.roadEdges[side-1], xs)
  far_edge = samples(model.roadEdges[2-side], xs)
  margins = [sign*(p-e) for p, e in zip(paint, near_edge)]
  # Nearby edges must follow the marking. A distant uncertain edge
  # must leave the full margin even after deducting three spreads.
  if near_std <= .35:
    supported = min(margins) >= -.10 and max(margins)-min(margins) <= .20
  else:
    supported = min(margins) >= .25 + 3.*near_std
  if (not supported or
      min(sign*(e+.04-y) for e, y in zip(far_edge, path)) < (2.40 if missing else 1.80) + 3.*far_std):
    return None
  # A marking peeling away from the road or a conflicting turn cannot
  # supply a target. Check the arc near and ahead against wheel and model.
  arc = (paint[2]-2.*paint[1]+paint[0])/25.
  ahead = (paint[3]-2.*paint[2]+paint[1])/25.
  heading = (paint[1]-paint[0])/5. - 2.5*arc
  k = model.action.desiredCurvature
  if not (abs(arc) <= .004 and abs(arc-ahead) <= .001 and abs(k) <= .004 and abs(heading) <= .025
          and abs(k-arc) <= .0015 and abs(measured-arc) <= .002 and abs(arc)*speed**2 <= .60):
    return None
  return sign, gaps[0], -sign*heading*speed, sign*arc, min(gaps)


class LineReturn:
  def __init__(self):
    self.frames = deque()
    self.ticks = 0
    self.reset()

  def reset(self):
    self.frames.clear()
    self.frame = self.stamp = self.last = self.side = None
    self.anchor = self.since = self.start = self.goal = None
    self.spent = False
    self.trim = 0.

  def update(self, model, speed, stamp, now, measured, recovery, permitted, exact):
    if not (permitted and 5. <= speed < 15. and 0. <= now-stamp <= .10 and isfinite(measured)):
      self.reset()
      return 0.
    try:
      frame = model.frameId
      if not isinstance(frame, int) or frame < 0:
        self.reset()
        return 0.
      if self.frame is not None and not (0. < now-self.last <= .03 and (
          (frame == self.frame and stamp == self.stamp) or
          (frame == self.frame+1 and .01 <= stamp-self.stamp <= .10))):
        self.reset()
        return 0.
      if frame != self.frame:
        observation = _measure(model, speed, measured, self.start is not None)
        if not observation or (self.frames and (self.side != observation[0] or abs(observation[1]-self.frames[-1][1]) > .08)):
          self.reset()
          return 0.
        self.side, gap, rate, arc, minimum = observation
        self.frame, self.stamp = frame, stamp
        self.frames.append((stamp, gap, rate, arc, minimum))
        while stamp-self.frames[0][0] > 1.10:
          self.frames.popleft()
    except (ValueError, TypeError, IndexError, AttributeError, OverflowError):
      self.reset()
      return 0.
    dt = now-self.last if self.last is not None else 0.
    self.last = now
    _, gap, rate, arc, minimum = self.frames[-1]
    floor = .5 * max(TYPICAL_WIDTH_M, recovery.lane_width.width)
    if self.anchor is None:
      if len(self.frames) >= 20 and stamp-self.frames[0][0] >= 1.-1e-6:
        gaps = [f[1] for f in self.frames]
        if max(gaps)-min(gaps) <= .10 and floor <= median(gaps) <= 1.85:
          self.anchor = median(gaps)
      return 0.
    projected = min(minimum, gap + .4*min(rate, 0.))
    if self.spent:
      # Never ratchet the target inwards on a continuing departure.
      if all(f[1] <= self.anchor+.05 for f in self.frames) and stamp-self.frames[0][0] >= 1.:
        self.reset()
      return 0.
    if self.start is None:
      if projected < self.anchor+.10 or not exact:
        self.since = None
        return 0.
      if self.since is None:
        self.since = stamp
      if stamp-self.since < .35-1e-6:
        return 0.
      self.start = stamp
      self.goal = max(floor, self.anchor+.05, gap-.10)
    if not exact or projected <= self.goal or now-self.start >= 1.25 or abs(measured-self.side*arc) > .002:
      self.spent = True
      self.start = None
      self.trim = 0.
      return 0.
    # Only reduce the outward component. An inward model request can
    # already cover the desired return. Leave its unwind to the base path.
    vv = speed**2
    amount = min(.045, .75*(projected-self.goal), .10*(1.25-(now-self.start)))
    need = (self.side*model.action.desiredCurvature-arc)*vv + amount
    self.trim = min(amount, max(0., need), self.trim+.045*dt)
    if self.trim > 0.:
      self.ticks += 1
    return -self.side*self.trim/vv
