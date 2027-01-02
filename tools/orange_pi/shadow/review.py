"""Causal low-speed study. Inputs are immutable observations, output is a local diagnostic.

The measurement is the constant deceleration magnitude that would stop short
of a *stationary* ground contact. It is neither a collision prediction nor a
requested acceleration. Nothing in this package sends messages to the car.
"""
from dataclasses import dataclass
from math import isfinite

import numpy as np

from ..device.vision.spec import AGE_NS
from ..lab.drive.across import slopes
from ..lab.drive.crossing import overlap
from ..lab.map_scene import inside_vehicle, position

CLASSES = {0: 'person', 1: 'bicycle', 2: 'car', 3: 'motorcycle', 5: 'bus', 7: 'truck'}
GAP_NS = 150_000_000
ENTER, STAY, REQUIRED = .55, .45, 3


@dataclass(frozen=True)
class Sample:
  session: str
  frame: int
  stamp: int
  pose: tuple | None
  path: tuple
  objects: tuple
  lead: str | None
  speed: float | None
  drive: bool | None
  gas: bool | None
  brake: bool | None
  longitudinal: bool | None


def finite(n):
  return type(n) in (int, float) and isfinite(n)


def path_prefix(points):
  # Never join a segment across bad data or far enough into a turn for x to reverse.
  path = []
  for x, y, *_ in points:
    if not (finite(x) and finite(y) and -1 <= x <= 110 and abs(y) <= 50) or (path and x <= path[-1][0]):
      break
    path.append((x, y))
  if len(path) >= 3 and path[0][0] <= 1:
    return np.asarray(path, dtype=float)
  return None


def vehicle_gate(s):
  if not finite(s.speed) or s.gas is None or s.brake is None:
    return 'vehicle'
  if s.gas is not False or s.brake is not False:
    return 'pedal'
  if s.lead in ('radar', 'model'):
    return 'lead'
  if s.longitudinal is False:
    return 'inactive'
  if s.lead != 'none':
    return 'unknown_lead'
  if s.longitudinal is not True or s.drive is not True:
    return 'vehicle'
  if not .5 <= s.speed <= 5:
    return 'speed'
  return None


def geometry(s):
  """Evaluate the full observed ground interval against this frame's path."""
  if not (s.pose and len(s.pose) == 4 and all(finite(v) for v in s.pose)
          and all(abs(v) < .6 for v in s.pose[:3]) and .4 < s.pose[3] < 3):
    return 'calibration', []
  path = path_prefix(s.path)
  if path is None:
    return 'path', []
  reason, matches = 'searching', []
  for obj in s.objects:
    ident, cls, score, left, top, right, bottom = obj
    if cls not in CLASSES or score < STAY or inside_vehicle(obj, s.objects):
      continue
    if not (.01 < left < right < .99 and .01 < top < bottom < .98):
      continue
    pos = position(s.pose, obj)
    if pos is None:
      continue
    distance, side, lo, hi = pos
    if not 2 <= lo <= distance <= hi <= 20:
      continue
    # Use the same calibrated rays and piecewise overlap test as the 3D replay.
    extent = slopes(s.pose, obj[3:])
    relation = overlap(path, *extent, lo, hi)
    if relation == 'overlap':
      matches.append((distance, ident, cls, score, side))
    elif relation == 'short':
      reason = 'short'
    elif reason != 'short':
      reason = 'outside'
  return ('overlap' if matches else reason), sorted(matches)


class Review:
  def __init__(self):
    self.session = None
    self.frame = self.stamp = None
    self.tracks = {}

  def clear(self):
    self.tracks.clear()

  def observe(self, sample, now):
    s = sample
    result = dict(frame=s.frame, frame_ns=s.stamp, lead=s.lead, count=0, controls=False)
    if not 0 <= now - s.stamp < AGE_NS:
      self.clear()
      return dict(result, reason='stale')
    if self.stamp is not None:
      if s.stamp <= self.stamp or (self.session == s.session and s.frame <= self.frame):
        self.clear()
        return dict(result, reason='order')
      if s.session != self.session or s.stamp - self.stamp > GAP_NS:
        self.clear()
    self.session, self.frame, self.stamp = s.session, s.frame, s.stamp
    camera, matches = geometry(s)
    result['camera'] = camera
    gate = vehicle_gate(s)
    if gate or not matches:
      self.clear()
      return dict(result, reason=gate or camera)

    # Entry needs three distinct, consecutive matches at the high threshold.
    # A confirmed track still needs positive evidence on every new frame.
    # A missing match, large jump, switched class or failed gate clears it.
    current, candidates = {}, []
    for distance, ident, cls, score, side in matches:
      key = ident, cls
      count, last_range, last_side = self.tracks.get(key, (0, distance, side))
      if abs(distance - last_range) > 1.5 or abs(side - last_side) > 1:
        count = 0
      if score < (STAY if count == REQUIRED else ENTER):
        continue
      count = min(count + 1, REQUIRED)
      current[key] = count, distance, side
      candidates.append((-count, distance, ident, cls))
    self.tracks = current
    if not candidates:
      return dict(result, reason='confidence')
    negative_count, distance, ident, cls = min(candidates)
    result.update(kind=CLASSES[cls], track=ident, count=-negative_count, range_m=distance)
    if -negative_count < REQUIRED:
      return dict(result, reason='confirming')
    # Research assumption only. Use one metre of clearance from the camera
    # origin and saturate the reported magnitude for comparison across runs.
    estimate = s.speed ** 2 / (2 * (distance - 1))
    return dict(result, reason='estimate', estimate_mps2=round(min(estimate, 3.), 3), clipped=estimate > 3.)
