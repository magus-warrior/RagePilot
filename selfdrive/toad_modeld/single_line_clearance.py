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
MAX_LANE_WIDTH_M = 4.2
EDGE_RESERVE_M = .25
EDGE_STD_MULTIPLIER = 3.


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


def clear_junction_until(raw, wall, now, *, apex=False):
  """Apex treats directionless offline fork matches as map advisories."""
  try:
    info = json.loads(raw)
    age = wall - info['published_at_unix']
    if not (info['onroad'] is True and info['junction_inputs_valid'] is True and 0. <= age < 1.5):
      return 0.
    cue = info['junction']
    # Only the offline graph emits these directionless matches. Route
    # maneuvers still veto tracking. Live lane and split checks run each tick.
    if cue is None or (apex and isinstance(cue, dict) and cue['source'] == 'offline' and
                       cue['kind'] in ('fork_candidate', 'fork') and cue['side'] is None and
                       type(cue['distance_m']) is int and 0 <= cue['distance_m'] <= 250):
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
  wide_span: float | None = None
  partial: bool = False


def apparent_widening(model, reference_width):
  """Weak markings may veto a correction, never establish the lane width."""
  try:
    left, right = model.laneLines[1], model.laneLines[2]
    if not (abs(left.x[0]) <= .01 and abs(right.x[0]) <= .01):
      return False
    span = right.y[0] - left.y[0]
    limit = MAX_LANE_WIDTH_M if reference_width is None else min(MAX_LANE_WIDTH_M, max(3.6, reference_width + .5))
    return math.isfinite(span) and span > limit
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return False


def check_boundary(model, speed, camera_offset, lane_width=TYPICAL_WIDTH_M, *, confidence_floor=.90, require_wide=False, allow_partial=False, chosen_side=None):
  """Return the usable marking and the result of the one-line geometry checks."""
  try:
    if not 2.7 <= lane_width <= 3.6:
      return None, 'width'
    target_distance = lane_width / 2.
    lp, rp = (model.laneLineProbs[i] for i in (1, 2))
    if not (0 <= lp <= 1. and 0 <= rp <= 1. and max(lp, rp) >= confidence_floor):
      return None, 'confidence'
    if chosen_side is None:
      if min(lp, rp) > .5:
        return None, 'confidence'
      side = 1 if lp > rp else 2
    elif chosen_side in (1, 2) and model.laneLineProbs[chosen_side] >= confidence_floor:
      # Apex has an established side during widening. Both markings may
      # remain visible. Keep the same opposite-paint and road-edge checks.
      side = chosen_side
    else:
      return None, 'confidence'
    sign = 1 if side == 1 else -1
    if not (0 <= model.laneLineStds[side] <= .25 and 5. <= speed <= 35. and math.isfinite(camera_offset)):
      return None, 'marking'
    ds = (0., 5., 10., max(12., min(30., speed * .8)))
    line = samples(model.laneLines[side], ds)
    path = [0.] + samples(model.position, ds[1:])
    gaps = [sign*(y - paint - camera_offset) for y, paint in zip(path, line)]
    if min(gaps) < 1.08 or max(gaps) > 2.1 or max(gaps)-min(gaps) > .20:
      return None, 'gap_range'
    if abs(line[2] - 2*line[1] + line[0]) > .04 or abs(line[1]-line[0]) > .15:
      return None, 'bend'

    # A weak line may contradict a proposed move. It cannot prove free space.
    weak = samples(model.laneLines[3-side], ds)
    widths = [sign*(b-a) for a, b in zip(line, weak)]
    if min(widths) < 2.7 or max(widths) > MAX_LANE_WIDTH_M or max(widths)-min(widths) > .35:
      return None, 'changing_width'
    if require_wide and (min(widths) < 3.7 or max(widths)-min(widths) > .15 or max(lp, rp) < .85):
      return None, 'changing_width'
    # Reserve room for the full possible displacement at every sample, even
    # though the controller only requests a small fraction on any given tick.
    if chosen_side is None:
      required = [target_distance + max(0., target_distance-gap) for gap in gaps]
    else:
      # A signed return toward the visible marking increases the room
      # opposite it. Check both the present and translated corridor at
      # every station, retaining the 1.08 m minimum and edge reserve.
      required = [max(1.08, 2.*target_distance-gap) for gap in gaps]
    if any(sign*(paint + camera_offset - y) + 1e-6 < room for paint, y, room in zip(weak, path, required)):
      return None, 'opposite_marking'

    other = 2-side
    far_std, near_std = model.roadEdgeStds[other], model.roadEdgeStds[side-1]
    if not (0. <= far_std < target_distance and 0. <= near_std < math.inf):
      return None, 'edge_uncertainty'
    far = samples(model.roadEdges[other], ds)
    # roadEdgeStds is the model's near-field lateral spread, not a
    # calibrated confidence interval. Deduct the margin along the full path.
    reserve = EDGE_RESERVE_M + EDGE_STD_MULTIPLIER * far_std
    available = [sign*(edge + camera_offset - y) for edge, y in zip(far, path)]
    partial = any(space < room + reserve for space, room in zip(available, required))
    if partial:
      # Keep the opposite marking veto, half-width and edge uncertainty
      # reserve at every station. Only spend the smallest remaining surplus.
      surplus = min(available) - reserve - target_distance
      if (not allow_partial or require_wide or max(lp, rp) < .90 or near_std > .35
          or max(widths) > 3.6 or max(widths)-min(widths) > .15 or surplus < .08
          or abs(line[2] - 2*line[1] + line[0]) > .01):
        return None, 'edge_margin'
    if near_std <= .35:
      near = samples(model.roadEdges[side-1], ds)
      if any(sign*(edge - paint) > .15 for edge, paint in zip(near, line)):
        return None, 'near_edge'
    opening = max(0., -sign*(line[1]-line[0]) / 5.)
    error = target_distance - max(max(gaps), gaps[0] + opening * max(12., 1.5*speed))
    if partial:
      # Leave another 5 cm and discount motion already opening the gap.
      error = min(error, min(.10, surplus - .05) - (target_distance - error - gaps[0]))
      if error < .03:
        return None, 'edge_margin'
      return Boundary(sign, gaps[0], error, partial=True), 'partial_clearance'
    return Boundary(sign, gaps[0], max(0., error), widths[0] if require_wide else None), 'accepted'
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None, 'invalid_geometry'


def measure_boundary(model, speed, camera_offset, lane_width=TYPICAL_WIDTH_M):
  return check_boundary(model, speed, camera_offset, lane_width)[0]


class LineClearance:
  """Confirm one side for a full second, independently of two-line recovery."""
  def __init__(self):
    self.reset()

  def reset(self):
    self.start = self.stamp = self.frame = self.last = self.measurement = None
    self.min_span = self.max_span = None
    self.trim = 0.

  def update(self, boundary, now, stamp, frame, speed, allowed):
    if (not allowed or boundary is None or not 5. <= speed <= 35. or
        not 0. <= now-stamp <= .15 or (self.last is not None and not 0. < now-self.last <= .10)):
      self.reset()
      return 0., 'gated'
    if self.frame is not None:
      if (frame != self.frame and (frame != self.frame+1 or not .01 <= stamp-self.stamp <= .10)
          or frame == self.frame and stamp != self.stamp or boundary.direction != self.measurement.direction
          or (self.measurement.wide_span is None) != (boundary.wide_span is None)
          or (self.measurement.partial and not boundary.partial)
          or abs(boundary.distance-self.measurement.distance) > .10):
        self.reset()
        return 0., 'gated'
    # A weak opposite marking may only veto clearance. Never let a trim
    # from the preceding narrow lane carry through the opening.
    if boundary.wide_span is not None:
      span = boundary.wide_span
      if self.min_span is None:
        self.min_span = self.max_span = span
      self.min_span = min(self.min_span, span)
      self.max_span = max(self.max_span, span)
      if self.max_span-self.min_span > .15:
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
