"""Lane centering for cars without a dedicated RAGE PILOT steering controller.

The driving model already follows the lane but can settle to one side. This
learns that steady offset from two clear lane lines and shifts the requested
curvature slightly. The car's own steering controller, tune and limits still
produce the command, so nothing here depends on one car's steering hardware.

Signs follow the driving model. Positive is right, and a positive offset means
the lane center is to the right of the car.
"""
from math import isfinite

from openpilot.selfdrive.controls.lib.ragepilot_camry import STEERING_MODE_KEY
from openpilot.selfdrive.frogpilot.ragepilot import RAGEPILOT_FINGERPRINT
from openpilot.selfdrive.toad_modeld.single_line_clearance import samples


def assist_supported(CP):
  """The Camry keeps its own controller."""
  return not CP.notCar and CP.carFingerprint != RAGEPILOT_FINGERPRINT


def assist_selected(params):
  """Steer only after Apex was chosen. An unset preference observes."""
  return params.get(STEERING_MODE_KEY) == b'apex'


class LaneAssist:
  MIN_SPEED, MAX_SPEED = 10., 35.  # m/s
  CONFIDENCE = .90
  MAX_STD = .25
  WIDTH = (2.7, 3.85)    # m
  WIDTH_SPREAD = .15     # along the lane, and against the confirmed width, m
  MAX_OFFSET = .60       # m, beyond this the car is not simply off center
  MAX_DEPARTURE = .50    # m, model path from the midpoint ahead
  MAX_ROAD_ACCEL = .85   # m/s²
  CONFIRM = 1.           # s of continuous evidence
  LIMIT = .12            # m/s², total correction
  GAIN = .05             # m/s² per m
  LEARN = .015           # m/s² per m per second
  RAMP = .06             # m/s³, applying
  RELEASE = .40          # m/s³, withdrawing
  SMOOTH = .10           # share of each camera frame

  def __init__(self, selected=False):
    self.selected = selected
    self.reset()

  def reset(self):
    self._forget('inactive')
    self.output = 0.
    self.last = None

  def _forget(self, reason):
    self.reason = reason
    self.start = self.stamp = self.offset = self.width = None
    self.learned = 0.

  @staticmethod
  def _toward(value, target, step):
    return min(target, value+step) if value < target else max(target, value-step)

  def _measure(self, model, speed, camera_offset):
    """Return the midpoint offset and lane width, or the reason to wait."""
    try:
      if str(model.meta.laneChangeState) != 'off' or str(model.meta.turnDirection) != 'none':
        return None, 'maneuver'
      probs, stds = [model.laneLineProbs[i] for i in (1, 2)], [model.laneLineStds[i] for i in (1, 2)]
      if not (all(self.CONFIDENCE <= p <= 1. for p in probs) and all(0. <= s <= self.MAX_STD for s in stds)):
        return None, 'confidence'
      ds = (0., 5., 10., max(12., min(30., speed*.8)))
      left, right = (samples(model.laneLines[i], ds) for i in (1, 2))
      widths = [r-l for l, r in zip(left, right)]
      if min(widths) < self.WIDTH[0] or max(widths) > self.WIDTH[1] or max(widths)-min(widths) > self.WIDTH_SPREAD:
        return None, 'width'
      # A model steering around something must win over the paint.
      ahead = (left[-1]+right[-1])/2. + camera_offset
      if not abs(samples(model.position, ds)[-1]-ahead) <= self.MAX_DEPARTURE:
        return None, 'model_departure'
      offset = (left[0]+right[0])/2. + camera_offset
      if not abs(offset) <= self.MAX_OFFSET:
        return None, 'offset'
      return (offset, sum(widths)/len(widths)), 'tracking'
    except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
      return None, 'invalid'

  def update(self, model, speed, curvature, now, stamp, *, active, override, paused, camera_offset):
    """Return the curvature to request. Log-only unless selected."""
    dt = now-self.last if self.last is not None else 0.
    self.last = now
    if not all(map(isfinite, (speed, curvature, now, stamp))) or not active or override or not 0. <= dt <= .10:
      # Hand over at once. Never keep pushing against the driver.
      self._forget('driver' if override else 'inactive')
      self.output = 0.
      return curvature

    measured, reason = None, 'paused'
    if not self.MIN_SPEED <= speed <= self.MAX_SPEED:
      reason = 'speed'
    elif not 0. <= now-stamp <= .15:
      reason = 'stale'
    elif abs(curvature)*speed**2 > self.MAX_ROAD_ACCEL:
      reason = 'bend'
    elif not paused:
      measured, reason = self._measure(model, speed, camera_offset)
    if measured and self.width is not None and abs(measured[1]-self.width) > self.WIDTH_SPREAD:
      measured, reason = None, 'changing_width'

    target = 0.
    if measured is None:
      self._forget(reason)
    else:
      if self.start is None:
        self.start, self.offset, self.width = now, *measured
      elif stamp != self.stamp:
        self.offset += self.SMOOTH*(measured[0]-self.offset)
      self.stamp = stamp
      self.reason = 'confirming'
      if now-self.start >= self.CONFIRM:
        self.reason = 'tracking'
        self.learned = max(-self.LIMIT, min(self.LIMIT, self.learned + self.LEARN*self.offset*dt))
        target = max(-self.LIMIT, min(self.LIMIT, self.learned + self.GAIN*self.offset))
    releasing = target == 0. or target*self.output < 0. or abs(target) < abs(self.output)
    self.output = self._toward(self.output, target, (self.RELEASE if releasing else self.RAMP)*dt)
    return curvature + self.output/speed**2 if self.selected and speed >= 1. else curvature

  def status(self):
    return dict(selected=self.selected, reason=self.reason, correction_mps2=round(self.output, 4),
                learned_mps2=round(self.learned, 4), offset_m=None if self.offset is None else round(self.offset, 3))
