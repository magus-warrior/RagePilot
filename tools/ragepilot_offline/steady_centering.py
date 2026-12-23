"""RAGE Pilot v21 centering for side-by-side simulation and recorded input replay.

This keeps the continuous law and its mode selection from 35ad2080. Share
RagePilot's geometry, feedback checks, line clearance and wide-lane rules.
Only the replay tools import this module. The live selector never imports it.
"""
import math

from openpilot.selfdrive.toad_modeld.path_recovery import (
  CamryCenteringFeedback, LaneGeometry, Observation, PathRecovery, confidence_percent, lane_geometry,
)
from openpilot.selfdrive.toad_modeld.single_line_clearance import HALF_BODY_M, TYPICAL_WIDTH_M, LaneWidth, LineClearance, apparent_widening, check_boundary
from openpilot.selfdrive.toad_modeld.wide_lane import WideLaneChoice


class SteadyCentering:
  """One continuous lane-centering trim, expressed as lateral acceleration.

  Positive error means the car is left of the reference and asks for positive
  (right) curvature. The driving model plans its own way back to the position
  it prefers, so a correction that switches off near the midpoint lets the car
  drift out and has to start again. This keeps a slow integral of the measured
  offset: it settles on the steady trim that cancels the model's preference
  and then stays there. Lost evidence freezes it and later fades it, and a
  maneuver fades it quickly. Only the driver's hands, a changed reference or
  setting, or invalid input end it in a single step.
  """
  VERSION = 21
  # Enough to overrule a model that pulls back to its own preferred line.
  MAX_LAT_ACCEL = .30
  MAX_CURVATURE = PathRecovery.MAX_CURVATURE
  DEAD_BAND_M = .02       # A soft band: the error grows from zero at its edge.
  FILTER_SECONDS = .30    # Smooths frame-to-frame lane jitter.
  KP = .15                # m/s² per metre of offset.
  KD = .20                # m/s² per m/s of drift across the lane.
  KI = .05                # m/s² per metre-second of sustained offset.
  RATE = .10              # m/s³ while following the lane.
  FADE_RATE = .03         # m/s³ after evidence has been missing for HOLD_SECONDS.
  RELEASE_RATE = .50      # m/s³ for a signal, a lane change, braking or stale data.
  HOLD_SECONDS = 1.0
  SETTLED_SPEED = .01     # m/s toward the reference that still counts as not closing.
  MAX_FRAME_GAP = .15

  def __init__(self):
    self.previous_time = None
    self.reset()

  def reset(self):
    self.integral = self.output = 0.
    self.error = self.drift = self.frame = self.stamp = self.lost = None
    self.saturated = False

  def _fade(self, rate, dt):
    step = rate * dt
    self.output -= max(-step, min(step, self.output))
    # Never let stored correction exceed what is still being requested.
    self.integral = max(-abs(self.output), min(abs(self.output), self.integral))

  def update(self, mode, *, now, model_time, frame, speed, error=0., drift=0., cap=MAX_LAT_ACCEL):
    """mode: 'measure', 'hold' (soft loss), 'release' (hard gate) or 'driver'.

    Returns the curvature trim and a state from the existing status vocabulary.
    """
    if not all(map(math.isfinite, (now, model_time, speed, error, drift, cap))) or speed < .5:
      self.previous_time = None
      mode, dt = 'driver', 0.
    else:
      dt = 0. if self.previous_time is None else now - self.previous_time
      self.previous_time = now
      if not 0. <= dt <= .2:
        mode = 'driver'
    if mode == 'driver':
      self.reset()
      return 0., 'gated'
    if mode == 'release':
      self._fade(self.RELEASE_RATE, dt)
      self.integral = 0.
      self.error = self.drift = None
      self.frame = self.stamp = self.lost = None
      return self._curvature(speed), 'gated'
    if mode == 'hold':
      if self.lost is None:
        self.lost = now
      if now - self.lost >= self.HOLD_SECONDS:
        self._fade(self.FADE_RATE, dt)
      return self._curvature(speed), 'paused'
    self.lost = None
    if frame != self.frame:
      # Lane evidence arrives at camera rate. Each frame counts once.
      step = 0. if self.stamp is None else model_time - self.stamp
      continuous = self.error is not None and 0. < step <= self.MAX_FRAME_GAP
      self.frame, self.stamp = frame, model_time
      if not continuous:
        self.error, self.drift = error, drift
      else:
        blend = 1. - math.exp(-step / self.FILTER_SECONDS)
        self.error += blend * (error - self.error)
        self.drift += blend * (drift - self.drift)
        outside = math.copysign(max(0., abs(self.error) - self.DEAD_BAND_M), self.error)
        # Stop accumulating once the request has reached its bound, and while
        # the car is already closing on the reference. The stored trim then
        # only grows for an offset that is not going away by itself.
        wound = self.saturated and outside * self.integral > 0.
        closing = -self.drift * math.copysign(1., outside) if outside else 0.
        if not wound and closing < self.SETTLED_SPEED:
          self.integral += self.KI * outside * step
        self.integral = max(-cap, min(cap, self.integral))
    outside = math.copysign(max(0., abs(self.error) - self.DEAD_BAND_M), self.error)
    request = self.integral + self.KP * outside + self.KD * self.drift
    self.saturated = abs(request) >= cap
    target = max(-cap, min(cap, request))
    step = self.RATE * dt
    self.output += max(-step, min(step, target - self.output))
    self.output = max(-cap, min(cap, self.output))
    # Inside the band the stored trim only holds position.
    return self._curvature(speed), 'recovering' if outside else 'centered_or_recovering'

  def _curvature(self, speed):
    trim = self.output / speed**2
    return max(-self.MAX_CURVATURE, min(self.MAX_CURVATURE, trim))


class SteadyPathRecovery:
  """20 Hz lane geometry feeding one continuous 100 Hz centering trim."""
  def __init__(self):
    self.confidence_pct = 90
    self.recovery = PathRecovery()
    self.steady = SteadyCentering()
    self.feedback = CamryCenteringFeedback()
    self.clearance = LineClearance()
    self.wide = WideLaneChoice()
    self.wide_target = 0.
    self.wide_ticks = 0
    self.lane_width = LaneWidth()
    self.boundary = self.line_check = None
    self.single_ticks = self.paired_ticks = 0
    self.reset_count = 0
    self.last_reset = None
    self.mode = None
    self.frame = None
    self.geometry = LaneGeometry()
    self.status = {}
    self.previous_stamp = None
    self.previous_width = None
    self.corridor_condition = 'unavailable'

  def update(self, model, *, speed, curvature, now, model_time, model_valid,
             enabled, active, override, blinker, limited=False, conditional=False, matched_output=False, clearance_allowed=False,
             confidence_pct=90, driver_time=None, driver_torque=0.):
    pct = confidence_percent(confidence_pct) if conditional else 90
    if pct != self.confidence_pct:
      # Never carry a trim or a learned width across different acceptance rules.
      self.confidence_pct = pct
      self.recovery = PathRecovery(pct)
      self.steady.reset()
      self.wide = WideLaneChoice()
      self.wide_target = 0.
      self.clearance.reset()
      self.lane_width = LaneWidth()
      self.frame = self.previous_stamp = self.previous_width = None
    try:
      frame = int(model.frameId)
      lane_change = str(model.meta.laneChangeState) != 'off'
      turning = str(model.meta.turnDirection) != 'none'
    except (AttributeError, TypeError, ValueError):
      frame, lane_change, turning = -1, True, True
    fresh = (model_valid and math.isfinite(now) and math.isfinite(model_time)
             and 0 <= now-model_time <= .2 and frame >= 0
             and (driver_time is None or 0. <= now-driver_time <= .05))
    if not enabled or not fresh:
      self.frame = None
      self.geometry = LaneGeometry()
      self.boundary = self.line_check = None
      self.previous_stamp = self.previous_width = None
      self.corridor_condition = 'unavailable'
    elif frame != self.frame:
      self.geometry = lane_geometry(model, speed, confidence_floor=self.recovery.confidence_floor)
      if clearance_allowed and active and not (override or blinker or turning or lane_change):
        self.lane_width.update(model_time, self.geometry.lane_width if self.geometry.condition == 'consistent' else None)
      else:
        self.lane_width = LaneWidth()
      self.boundary = self.line_check = None
      self.corridor_condition = self.geometry.condition
      if conditional and self.geometry.condition == 'weak_lines':
        verified = self.lane_width.verified_at
        reference = self.lane_width.width if verified is not None and 0. <= model_time - verified <= 10. else None
        widening = apparent_widening(model, reference)
        if widening and not (clearance_allowed and matched_output):
          self.line_check = 'changing_width'
        elif clearance_allowed:
          # A wider span can only regain away-from-paint clearance after
          # independent checks of width, opposite edge and stable gap.
          width = max(TYPICAL_WIDTH_M, self.lane_width.width) if widening else self.lane_width.width
          self.boundary, self.line_check = check_boundary(
            model, speed, .04, width, confidence_floor=self.recovery.confidence_floor, require_wide=widening)
        if self.line_check == 'changing_width':
          self.corridor_condition = 'changing_width'
      if self.previous_stamp is not None and not 0. < model_time-self.previous_stamp <= .15:
        self.corridor_condition = 'frame_gap'
      elif self.previous_width is not None and self.geometry.valid and abs(self.geometry.lane_width-self.previous_width) > .25:
        self.corridor_condition = 'width_jump'
      self.previous_stamp = model_time
      self.previous_width = self.geometry.lane_width if self.geometry.valid else None
      self.frame = frame
    elif conditional and model_time != self.previous_stamp:
      # Re-publishing a frame with a different timestamp cannot renew its evidence.
      self.corridor_condition = 'repeated_frame'
    geometry = self.geometry
    # Navigation is a veto only. A reported junction cannot acquire or inherit a side.
    condition = self.corridor_condition
    if not enabled:
      condition = 'disabled'
    elif not fresh:
      condition = 'stale'
    elif override:
      condition = 'driver'
    elif not active or limited:
      condition = 'inactive' if not active else 'limited'
    elif blinker or lane_change or turning:
      condition = 'maneuver'
    straight = abs(curvature) <= PathRecovery.MAX_BASE_CURVATURE
    allowed = (conditional and enabled and fresh and active and clearance_allowed and matched_output
               and not limited and not (blinker or lane_change or turning)
               and (self.corridor_condition == 'consistent' or
                    (self.corridor_condition == 'path_crossing' and geometry.wide is not None
                     and max(map(abs, geometry.wide.biases)) <= .03))
               and 5. <= speed <= 35. and straight)
    minimum_gap = max(TYPICAL_WIDTH_M, self.lane_width.width) * .5
    observe_width = (conditional and enabled and fresh and active and clearance_allowed
                     and not (override or blinker or lane_change or turning))
    self.wide.update(geometry, frame, model_time, now, driver_time, driver_torque, override, allowed, minimum_gap,
                     observe_width=observe_width)
    choosing = bool(self.wide.direction) or (self.wide.selected_at is not None and model_time <= self.wide.selected_at)
    if choosing:
      condition = 'driver'
    # A tug selects a reference inside two markings. Only use it on a
    # stable parallel section. A changing or conflicting path gets no trim.
    target, bias = 0., geometry.path_bias
    consistent = self.corridor_condition == 'consistent'
    if self.wide.ready and self.wide.side and not (override or choosing):
      target, bias, consistent = self.wide.reference(geometry)
      if abs(geometry.lane_offset-target) > .50 or abs(bias) > .50:
        # A distant reference cannot extend the ordinary correction range.
        target, bias, consistent = 0., geometry.path_bias, self.corridor_condition == 'consistent'
      if not limited:
        condition = 'consistent' if consistent else 'path_crossing'
    elif conditional and geometry.wide is not None and geometry.wide.opening:
      consistent = False
      if condition == 'consistent':
        condition = 'changing_width'
    elif conditional and self.corridor_condition == 'path_crossing' and geometry.valid:
      # Held at the midpoint, the car sees the model's path cross toward the
      # side it prefers. The two markings still define the lane.
      consistent = True
      if condition == 'path_crossing':
        condition = 'consistent'
    # A chosen side is a different reference. Nothing carries across the change.
    if bool(target) != bool(self.wide_target) or target*self.wide_target < 0.:
      self.recovery.reset()
      self.steady.reset()
    self.wide_target = target
    # Mutually exclusive. A single marking never supplies a lane midpoint.
    wide_clearance = self.boundary is not None and self.boundary.wide_span is not None
    single = (conditional and clearance_allowed and condition == 'weak_lines' and self.boundary is not None
              and (not wide_clearance or matched_output) and straight)
    gap_trim, gap_state = self.clearance.update(self.boundary, now, model_time, frame, speed, single)
    gate = None
    if not conditional:
      trim, state = self.recovery.update(Observation(
        now=now, model_time=model_time, frame=frame, speed=speed, curvature=curvature,
        lane_offset=geometry.lane_offset, path_bias=bias, lane_width=geometry.lane_width, confidence=geometry.confidence,
        geometry_valid=geometry.valid and fresh and enabled, active=active and not limited, override=override,
        lane_change=lane_change or turning, blinker=blinker, lane_slope=geometry.lane_slope,
        lane_curvature=geometry.lane_curvature))
      gate = self.recovery.gate
      if gate == 'geometry':
        gate = self.corridor_condition if fresh and enabled else condition
      confirmed, mode = self.recovery.confirmed, None
    else:
      error = geometry.lane_offset - target
      # Withdraw at once for the driver. Fade quickly for a maneuver or missing
      # data. Any other doubt about the lane freezes the trim, then fades it.
      if not enabled or override or choosing:
        mode, gate = 'driver', 'disabled' if not enabled else 'driver'
      elif not fresh or not active or blinker or lane_change or turning or single:
        mode = 'release'
        gate = 'stale' if not fresh else 'inactive' if not active else 'one_line' if single else 'maneuver'
      elif not (geometry.valid and consistent):
        mode, gate = 'hold', self.corridor_condition if self.corridor_condition != 'consistent' else condition
      elif limited:
        mode, gate = 'hold', 'steering_feedback'
      elif not 5. <= speed <= 35.:
        mode, gate = 'hold', 'speed'
      elif not straight:
        mode, gate = 'hold', 'turn'
      elif abs(error) > .5:
        mode, gate = 'hold', 'lane_offset'
      elif abs(geometry.path_bias) > .5:
        # A plan that leaves the lane is a maneuver this trim must not oppose.
        mode, gate = 'hold', 'path_bias'
      else:
        mode = 'measure'
      if (target and mode != 'measure') or (self.wide.side and not self.wide.ready):
        # Holding a chosen side needs current evidence on every tick, and a
        # fresh choice is never opposed while its reference is being prepared.
        mode = 'driver'
      before = self.steady.output
      trim, state = self.steady.update(
        mode, now=now, model_time=model_time, frame=frame, speed=speed, error=error,
        # The fitted lane slope is relative to the vehicle heading.
        drift=speed * geometry.lane_slope, cap=.06 if target else SteadyCentering.MAX_LAT_ACCEL)
      if mode in ('driver', 'release') and self.mode in ('measure', 'hold') and before:
        self.reset_count += 1
        self.last_reset = dict(count=self.reset_count, reason=gate, mono=round(now, 3) if math.isfinite(now) else None,
                               lat_accel=round(before, 4), paired=bool(matched_output), limited=bool(limited))
      self.mode = mode
      confirmed = mode == 'measure'
      if single:
        # The fading two-line trim and the one-line clearance share one bound.
        bound = min(SteadyCentering.MAX_CURVATURE, PathRecovery.MAX_LAT_ACCEL / max(speed, .5)**2)
        trim, state = max(-bound, min(bound, trim + gap_trim)), gap_state
        condition = 'left_line' if self.boundary.direction > 0 else 'right_line'
        confirmed, gate = bool(gap_trim), None
    # The status heartbeat is slower than the control loop. Keep cumulative
    # request counts so a short intervention isn't lost between snapshots.
    if trim:
      if single:
        self.single_ticks += 1
      else:
        self.paired_ticks += 1
        if target:
          self.wide_ticks += 1
    steady = self.steady
    self.status = {'path_recovery_gate': gate, 'centering_last_reset': self.last_reset,
                   'path_recovery_version': SteadyCentering.VERSION,
                   'lane_confidence_pct': self.confidence_pct, 'visible_line_check': self.line_check,
                   'wide_lane_last_end': self.wide.last_end, 'wide_lane_cue': self.wide.cue, 'wide_lane_ready': self.wide.opened is not None,
                   'wide_lane_request_ticks': self.wide_ticks,
                   'wide_lane_opening': bool(geometry.wide and geometry.wide.opening),
                   'wide_lane_side': {1: 'left', -1: 'right'}.get(self.wide.side),
                   'wide_lane_source': 'tug' if self.wide.selected else None,
                   'wide_lane_target_left_m': target, 'wide_lane_min_gap_m': self.wide.minimum_gap if target else None,
                   'one_line_request_ticks': self.single_ticks, 'two_line_request_ticks': self.paired_ticks,
                   'visible_line_target_m': (minimum_gap if wide_clearance else self.lane_width.width * .5) if single else None,
                   'visible_line_gap_m': self.boundary.distance - HALF_BODY_M if single else None,
                   'conditional_centering': bool(conditional), 'centering_condition': condition,
                   'centering_paired': bool(matched_output), 'centering_mode': mode,
                   'centering_lat_accel': steady.output if conditional else None,
                   'centering_stored_lat_accel': steady.integral if conditional else None,
                   'centering_filtered_offset_m': steady.error if conditional else None,
                   'centering_at_limit': bool(conditional and steady.saturated),
                   'path_recovery_confirmed': bool(confirmed),
                   'path_recovery_enabled': bool(enabled), 'path_recovery_state': state,
                   # For two markings, active means moving the car. A stored trim that only holds position is not.
                   'path_recovery_active': bool(trim) and (not conditional or single or state == 'recovering'),
                   'path_recovery_curvature_delta': trim,
                   'path_recovery_lane_offset_m': geometry.lane_offset if geometry.valid else None,
                   'path_recovery_path_bias_m': geometry.path_bias if geometry.valid else None}
    return curvature + trim
