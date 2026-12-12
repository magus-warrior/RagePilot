"""One visible Camry boundary provides a clearance constraint, never a lane center."""
from bisect import bisect_right
from collections import deque
from dataclasses import dataclass
from statistics import median
import json
import math

# 2022 Camry Hybrid overall body width, excluding mirrors (Toyota brochure, p. 23).
HALF_BODY_M = 72.4 * .0254 / 2.
# Median of 156 verified two-line samples on this Camry. Use a recent
# stable measured width instead when the current lane is observable.
TYPICAL_WIDTH_M = 3.09


class LaneWidth:
  def __init__(self):
    self.widths = deque(maxlen=20)
    self.last = self.verified_at = None
    self.width = TYPICAL_WIDTH_M

  def update(self, stamp, width=None):
    if self.last is not None and not 0. < stamp-self.last <= .15:
      self.__init__()
    self.last = stamp
    if width is None or not 2.7 <= width <= 3.6:
      self.widths.clear()
    else:
      self.widths.append(width)
      if len(self.widths) == self.widths.maxlen and max(self.widths) - min(self.widths) <= .15:
        self.width = median(self.widths)
        self.verified_at = stamp
    # Don't step the target outward on expiry in a narrower lane.
    if self.verified_at is None or stamp-self.verified_at > 10.:
      self.width = min(self.width, TYPICAL_WIDTH_M)
    return self.width


def clear_junction_until(raw, wall, now):
  """Only a recent on-road report can remove the split/exit veto."""
  try:
    info = json.loads(raw)
    age = wall - info['published_at_unix']
    if (info['onroad'] is True and info['junction_inputs_valid'] is True and
        info['junction'] is None and 0. <= age < 1.5):
      return now + 1.5 - age
  except (ValueError, KeyError, TypeError, OverflowError):
    pass
  return 0.


def localizer_ready(sm, now):
  if not sm.all_checks(['liveLocationKalman', 'liveCalibration']):
    return False
  loc = sm['liveLocationKalman']
  return (loc.inputsOK and loc.sensorsOK and loc.posenetOK and loc.deviceStable and
          sm['liveCalibration'].calStatus == 'calibrated' and
          0. <= now - sm.logMonoTime['liveLocationKalman'] * 1e-9 <= .15 and
          0. <= now - sm.logMonoTime['liveCalibration'] * 1e-9 <= .6)


def samples(line, distances):
  xs, ys = list(line.x), list(line.y)
  if (len(xs) != len(ys) or len(xs) < 2 or xs[0] > distances[0] or xs[-1] < distances[-1]
      or not all(map(math.isfinite, xs + ys)) or any(a >= b for a, b in zip(xs, xs[1:]))):
    raise ValueError('Invalid line coverage')
  result = []
  for x in distances:
    i = min(len(xs)-2, bisect_right(xs, x)-1)
    result.append(ys[i] + (ys[i+1]-ys[i]) * (x-xs[i]) / (xs[i+1]-xs[i]))
  return result


@dataclass(frozen=True)
class Boundary:
  direction: int  # +1 corrects right, away from a visible left line
  distance: float
  error: float


def measure_boundary(model, speed, camera_offset, lane_width=TYPICAL_WIDTH_M):
  """Require one reliable marking and room on the opposite side of the model path."""
  try:
    if not 2.7 <= lane_width <= 3.6:
      return None
    target_distance = lane_width / 2.
    lp, rp = (model.laneLineProbs[i] for i in (1, 2))
    if not (0 <= lp <= 1. and 0 <= rp <= 1. and min(lp, rp) <= .5 and max(lp, rp) >= .9):
      return None
    side = 1 if lp > rp else 2
    sign = 1 if side == 1 else -1
    if not (0 <= model.laneLineStds[side] <= .25 and 5. <= speed <= 35. and math.isfinite(camera_offset)):
      return None
    ds = (0., 5., 10., max(12., min(30., speed * .8)))
    line = samples(model.laneLines[side], ds)
    path = [0.] + samples(model.position, ds[1:])
    # The same lateral camera correction applies to both sides.
    gaps = [sign*(y - paint - camera_offset) for y, paint in zip(path, line)]
    if min(gaps) < 1.08 or max(gaps) > 2.1 or max(gaps)-min(gaps) > .20:
      return None
    if abs(line[2] - 2*line[1] + line[0]) > .04 or abs(line[1]-line[0]) > .15:
      return None
    # The missing marking cannot establish free space. Require a reliable
    # opposite road edge and veto conflicts with the near edge or other paint.
    other = 2-side
    if not (0 <= model.roadEdgeStds[other] <= .35 and 0 <= model.roadEdgeStds[side-1] < math.inf):
      return None
    far = samples(model.roadEdges[other], ds)
    if any(sign*(edge + camera_offset - y) < target_distance + .25 for edge, y in zip(far, path)):
      return None
    if 0 <= model.roadEdgeStds[side-1] <= .35:
      near = samples(model.roadEdges[side-1], ds)
      if any(sign*(edge - paint) > .15 for edge, paint in zip(near, line)):
        return None
    weak = samples(model.laneLines[3-side], ds)
    if any(sign*(paint + camera_offset - y) < target_distance for paint, y in zip(weak, path)):
      return None
    # Only intervene if the current position AND the projected path stay
    # inside the gap. A path already moving clear gets no correction.
    opening = max(0., -sign*(line[1]-line[0]) / 5.)
    error = target_distance - max(max(gaps), gaps[0] + opening * max(12., 1.5*speed))
    return Boundary(sign, gaps[0], max(0., error))
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None


class LineClearance:
  """Confirm one side for a full second, independently of two-line recovery."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.start = self.stamp = self.frame = self.last = self.measurement = None
    self.trim = 0.

  def update(self, boundary, now, stamp, frame, speed, allowed):
    if (not allowed or boundary is None or not 5. <= speed <= 35. or
        not 0. <= now-stamp <= .15 or (self.last is not None and not 0. < now-self.last <= .10)):
      self.reset()
      return 0., 'gated'
    if self.frame is not None:
      if (frame != self.frame and (frame != self.frame+1 or not .01 <= stamp-self.stamp <= .10)
          or frame == self.frame and stamp != self.stamp or boundary.direction != self.measurement.direction
          or abs(boundary.distance-self.measurement.distance) > .10):
        self.reset()
        return 0., 'gated'
    dt = 0. if self.last is None else now-self.last
    self.last, self.stamp, self.frame, self.measurement = now, stamp, frame, boundary
    if boundary.error <= 0. or (self.start is None and boundary.error < .03):
      self.start = None
      self.trim = 0.
      return 0., 'clearance_ok'
    if self.start is None:
      self.start = stamp
    if stamp - self.start < 1.:
      return 0., 'confirming'
    # Half the two-line acceleration cap, with no pull toward the marking.
    target = min(.0015, .06 / speed**2, 2.*boundary.error / max(12., speed*1.5)**2)
    step = min(.0003, .045 / speed**2) * dt
    self.trim = min(target, self.trim + step)
    return boundary.direction*self.trim, 'recovering'
