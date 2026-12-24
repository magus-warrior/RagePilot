"""Lane centering for cars without a dedicated RAGE PILOT steering controller.

The driving model already follows the lane but can settle to one side. This
learns that steady offset from two clear lane lines and shifts the requested
curvature slightly. With one trusted line it adds clearance from the paint. In
a wide lane a short tug picks a side. The single-line and wide-lane checks are
the ones the Camry uses. The car's own steering controller, tune and limits
still produce the command, so nothing here depends on one car's hardware.

Signs follow the driving model. Positive is right, and a positive offset means
the lane center is to the right of the car.
"""
from math import isfinite

from openpilot.selfdrive.controls.lib.ragepilot_camry import STEERING_MODE_KEY
from openpilot.selfdrive.frogpilot.ragepilot import RAGEPILOT_FINGERPRINT
from openpilot.selfdrive.toad_modeld.path_recovery import LaneGeometry, lane_geometry
from openpilot.selfdrive.toad_modeld.single_line_clearance import (LaneWidth, LineClearance, TYPICAL_WIDTH_M, apparent_widening,
                                                                   check_boundary, samples)
from openpilot.selfdrive.toad_modeld.wide_lane import WideLaneChoice


def assist_supported(CP):
  """The Camry keeps its own controller."""
  return not CP.notCar and CP.carFingerprint != RAGEPILOT_FINGERPRINT


def assist_selected(params):
  """Apex is the default. Any other choice follows the model and only logs."""
  return params.get(STEERING_MODE_KEY) in (None, b'', b'apex')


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
  WIDE_LIMIT = .06       # m/s², toward a side the driver picked
  MAX_CURVATURE = .0015  # 1/m, single-line and wide-lane checks

  def __init__(self, selected=False):
    self.selected = selected
    self.reset()

  def reset(self):
    self._forget('inactive')
    self.output = 0.
    self.last = None
    self.condition, self.state = 'inactive', 'gated'
    self._clear_road_history()
    self.wide = WideLaneChoice()

  def _clear_road_history(self):
    self.frame = None
    self.geometry, self.boundary, self.line_check = LaneGeometry(), None, None
    self.lane_width, self.clearance = LaneWidth(), LineClearance()

  def _forget(self, reason):
    self.reason = reason
    self.start = self.stamp = self.offset = self.width = None
    self.learned = 0.
    self.target = 0.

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

  def _observe(self, model, speed, stamp, camera_offset, allowed):
    """Fit each camera frame once and keep the last measured lane width."""
    frame = int(model.frameId)
    if frame == self.frame:
      return
    self.frame = frame
    self.geometry = g = lane_geometry(model, speed, camera_offset, confidence_floor=self.CONFIDENCE)
    self.boundary = self.line_check = None
    if not allowed:
      self.lane_width = LaneWidth()
      return
    measured = g.condition == 'consistent' or (g.condition == 'path_crossing' and g.path_centered)
    self.lane_width.update(stamp, g.lane_width if measured else None)
    if g.condition == 'weak_lines':
      verified = self.lane_width.verified_at
      reference = self.lane_width.width if verified is not None and 0. <= stamp-verified <= 10. else None
      widening = apparent_widening(model, reference)
      width = max(TYPICAL_WIDTH_M, self.lane_width.width) if widening else self.lane_width.width
      self.boundary, self.line_check = check_boundary(model, speed, camera_offset, width,
                                                      confidence_floor=self.CONFIDENCE, require_wide=widening)

  def _choose_side(self, now, stamp, driver_time, torque, pressed, allowed, observe):
    """Offer a side in a wide lane. Return the selected reference, if any."""
    g = self.geometry
    ready = allowed and (g.condition == 'consistent' or (g.condition == 'path_crossing' and g.wide is not None and
                                                        max(map(abs, g.wide.biases)) <= .03))
    # Torque units differ between cars. Their own driver threshold supplies the
    # pulse and only the direction comes from the sensor. Positive is left.
    pulse = (100. if torque > 0. else -100.) if pressed and torque else 0.
    self.wide.update(g, self.frame, stamp, now, driver_time, pulse, pressed, ready,
                     max(TYPICAL_WIDTH_M, self.lane_width.width)*.5, observe_width=observe)
    if not (self.wide.ready and self.wide.side) or pressed:
      return None
    target, _, consistent = self.wide.reference(g)
    return target if consistent and abs(g.lane_offset-target) <= .50 else None

  def _track(self, error, width, now, stamp, dt, limit):
    """Learn a steady offset once it has been measured for a second."""
    if self.start is None:
      self.start, self.offset, self.width = now, error, width
    elif stamp != self.stamp:
      self.offset += self.SMOOTH*(error-self.offset)
    self.stamp = stamp
    if now-self.start < self.CONFIRM:
      self.reason = self.state = 'confirming'
      return 0.
    self.reason, self.state = 'tracking', 'recovering'
    self.learned = max(-limit, min(limit, self.learned + self.LEARN*self.offset*dt))
    return max(-limit, min(limit, self.learned + self.GAIN*self.offset))

  def update(self, model, speed, curvature, now, stamp, *, active, override, paused, camera_offset, maneuver=False,
             clear_road=True, blindspot=False, driver_time=None, torque=0.):
    """Return the curvature to request. Log-only unless selected."""
    dt = now-self.last if self.last is not None else 0.
    self.last = now
    self.state = 'gated'
    if not all(map(isfinite, (speed, curvature, now, stamp))) or not active or not 0. <= dt <= .10 or maneuver:
      # Hand over at once. Never keep pushing against the driver.
      self.condition = 'maneuver' if active and maneuver else 'inactive'
      self._forget(self.condition)
      self._clear_road_history()
      self.wide.reset(self.condition)
      self.output = 0.
      return curvature

    fresh = 0. <= now-stamp <= .15
    side_checks = fresh and clear_road and not (paused or blindspot) and 5. <= speed <= self.MAX_SPEED and abs(curvature) <= self.MAX_CURVATURE
    reference = None
    try:
      turning = str(model.meta.laneChangeState) != 'off' or str(model.meta.turnDirection) != 'none'
      self._observe(model, speed, stamp, camera_offset, side_checks and not (override or turning))
      reference = self._choose_side(now, stamp, driver_time, torque, override, side_checks and not turning,
                                    side_checks and not (override or turning))
    except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
      self._clear_road_history()
      self.wide.reset('invalid')
    if override:
      # Only the side choice may read a driver's tug.
      self.condition = 'driver'
      self._forget('driver')
      self.clearance.reset()
      self.output = 0.
      return curvature

    measured, reason = None, 'paused'
    if not self.MIN_SPEED <= speed <= self.MAX_SPEED:
      reason = 'speed'
    elif not fresh:
      reason = 'stale'
    elif not clear_road:
      reason = 'junction'
    elif abs(curvature)*speed**2 > self.MAX_ROAD_ACCEL:
      reason = 'bend'
    elif not paused:
      measured, reason = self._measure(model, speed, camera_offset)

    # Line clearance has its own one second check and never pulls toward paint.
    gap, gap_state = self.clearance.update(self.boundary, now, stamp, self.frame, speed, side_checks and self.boundary is not None)
    limit, target = self.LIMIT, 0.
    if reference is not None:
      if reference*self.target <= 0.:
        self._forget('side')
      self.target, limit = reference, self.WIDE_LIMIT
      target = self._track(self.geometry.lane_offset-reference, None, now, stamp, dt, limit)
      self.condition = 'consistent'
    elif self.boundary is not None and side_checks:
      self._forget('single_line')
      self.condition = 'left_line' if self.boundary.direction > 0 else 'right_line'
      self.state = gap_state
      target = gap*speed**2
    else:
      if self.target or (measured and self.width is not None and abs(measured[1]-self.width) > self.WIDTH_SPREAD):
        measured, reason = None, 'changing_width'
      if measured is None:
        self._forget(reason)
        self.condition = {'confidence': 'weak_lines', 'width': 'changing_width', 'changing_width': 'changing_width', 'speed': 'slow',
                          'stale': 'stale', 'maneuver': 'maneuver', 'paused': 'limited'}.get(reason, 'path_crossing')
      else:
        target = self._track(*measured, now, stamp, dt, limit)
        self.condition = 'consistent'
    releasing = target == 0. or target*self.output < 0. or abs(target) < abs(self.output)
    self.output = self._toward(self.output, target, (self.RELEASE if releasing else self.RAMP)*dt)
    return curvature + self.output/speed**2 if self.selected and speed >= 1. else curvature

  def status(self):
    return dict(selected=self.selected, reason=self.reason, condition=self.condition, line_check=self.line_check,
                side={1: 'left', -1: 'right'}.get(self.wide.side), correction_mps2=round(self.output, 4),
                learned_mps2=round(self.learned, 4), offset_m=None if self.offset is None else round(self.offset, 3))

  def display_status(self, speed):
    """The fields the driving display already reads for the Camry."""
    active = self.selected and self.output != 0.
    evidence = self.geometry.wide
    return dict(path_recovery_enabled=self.selected, path_recovery_active=active, path_recovery_state=self.state,
                path_recovery_confirmed=self.state == 'recovering', centering_mode='assist',
                path_recovery_curvature_delta=self.output/max(speed, 1.)**2 if active else 0.,
                centering_condition=self.condition, lane_confidence_pct=round(self.CONFIDENCE*100),
                wide_lane_cue=self.wide.cue if self.selected else None, wide_lane_ready=self.selected and self.wide.cue is not None,
                wide_lane_prompt_only=self.wide.prompt_only, wide_lane_opening=bool(evidence and evidence.opening),
                wide_lane_side={1: 'left', -1: 'right'}.get(self.wide.side) if self.selected else None)
