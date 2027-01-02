"""Linear Toyota steering port from FrogAi/FrogPilot adeb39e6."""
import math
import numpy as np
from collections import deque

from cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.car.toyota.values import TOYOTA_STEER_COMMAND_SCALE
from openpilot.selfdrive.car.interfaces import FRICTION_THRESHOLD
from openpilot.selfdrive.controls.lib.drive_helpers import MIN_SPEED, get_friction
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.frogpilot_torque_pid import PIDController
from openpilot.selfdrive.controls.lib.vehicle_model import ACCELERATION_DUE_TO_GRAVITY

# At higher speeds (25+mph) we can assume:
# Lateral acceleration achieved by a specific car correlates to
# torque applied to the steering rack. It does not correlate to
# wheel slip, or to speed.

# This controller applies torque to achieve desired lateral
# accelerations. To compensate for the low speed effects we
# use a LOW_SPEED_FACTOR in the error. Additionally, there is
# friction in the steering wheel that needs to be overcome to
# move it at all, this is compensated for too.

LOW_SPEED_X = [0, 10, 20, 30]
LOW_SPEED_Y = [15, 13, 10, 5]

MAX_LAT_JERK_UP = 2.5            # m/s^3


class SteeringRebound:
  """Damp an isolated small rebound in same-direction torque on a straight road."""

  def __init__(self):
    self.previous = self.older = self.last_highway = None
    self.city_demands = deque(maxlen=5)
    self.last_demand = self.last_request = None

  def smooth_city_rise(self, steer, eligible):
    # When only one line is strong, the model can step every five control
    # ticks. Average at most one frame of raw, same-direction requests.
    # Only trim increases. Never queue torque or filter driver handover.
    demands = self.city_demands
    if not eligible or not 0. < abs(steer) < .5:
      demands.clear()
      return steer
    if demands and (steer * demands[-1] <= 0. or abs(steer - demands[-1]) >= .06 or abs(steer) < abs(demands[-1])):
      demands.clear()
    demands.append(steer)
    mean = sum(demands) / len(demands)
    return math.copysign(min(abs(steer), max(abs(mean), abs(steer) - .02)), steer)

  def limit_rise(self, steer, eligible, *, centering=False):
    # Stay inside Toyota's rise with room for rounding. Never pace a
    # reversal, zero request, loss of eligibility or large release.
    previous = self.last_request
    if not eligible or not 0. < abs(steer) < .5:
      self.last_request = None
      return steer
    if previous is not None and previous * steer > 0.:
      # A slightly oversized release can interrupt centering before
      # Toyota returns the packet. Ask for the same integer command as
      # its 25-unit limiter. Do not queue the excess for a future tick.
      if centering and abs(steer) > .05 and abs(steer) < abs(previous):
        prior = round(abs(previous) * TOYOTA_STEER_COMMAND_SCALE)
        drop = prior - round(abs(steer) * TOYOTA_STEER_COMMAND_SCALE)
        if 25 < drop <= 31:
          steer = math.copysign((prior - 25) / TOYOTA_STEER_COMMAND_SCALE, steer)
      steer = math.copysign(min(abs(steer), abs(previous) + .009), steer)
    self.last_request = steer
    return steer

  def split_increase(self, steer, eligible):
    # Share a small same-direction rise between two control ticks.
    # Remember only the raw demand. Never carry a queued steering target.
    previous = self.last_demand
    self.last_demand = steer if eligible and 0. < abs(steer) < .8 else None
    if self.last_demand is None or previous is None or previous * steer <= 0.:
      return steer
    rise = abs(steer) - abs(previous)
    if .009 < rise < .03:
      steer -= math.copysign(min(.5*rise, rise-.009, .03-rise), steer)
    return steer

  def damp_increase(self, steer, eligible):
    # A small rise over two control ticks can interrupt the next
    # centering request. Reduce only same-direction increases and
    # compare with the unmodified sample so the delay cannot accumulate.
    previous = self.last_highway
    self.last_highway = steer if eligible and abs(steer) < .5 else None
    if self.last_highway is None or previous is None or previous * steer <= 0.:
      return steer
    rise = abs(steer) - abs(previous)
    if .005 < rise < .03:
      steer -= math.copysign(min(.01, rise-.005, .03-rise), steer)
    return steer

  def update(self, steer, eligible):
    older, previous = self.older, self.previous
    if not eligible or not 0. < abs(steer) < .5:
      self.previous = self.older = None
      return steer
    self.older, self.previous = previous, steer
    if older is None or previous * steer <= 0. or older * steer <= 0.:
      return steer
    # Never increase the fresh request or delay a reduction or sign change.
    # Use the raw samples so sustained ramps and steady torque pass through.
    fall = abs(older) - abs(previous)
    rise = abs(steer) - abs(previous)
    if not (0. < fall <= .03 and 0. < rise <= .03):
      return steer
    return math.copysign(abs(steer) - min(.005, .5*fall, .5*rise), steer)


class CurveExit:
  """Damp torque reapplied into a receding bend while the wheels still exceed the target."""

  def __init__(self):
    self.curvatures = deque(maxlen=round(.15 / DT_CTRL))
    self.previous = 0.
    self.countersteer_age = math.inf

  def update(self, steer, desired, measured_accel, speed, eligible):
    if not eligible or not all(map(math.isfinite, (desired, measured_accel, steer, speed))):
      self.curvatures.clear()
      self.previous = 0.
      self.countersteer_age = math.inf
      return steer

    direction = math.copysign(1., desired)
    if self.curvatures and self.curvatures[-1] * direction < abs(desired):
      self.curvatures.clear()
      self.countersteer_age = math.inf
    if len(self.curvatures) == self.curvatures.maxlen:
      start = self.curvatures[0] * direction * speed**2
      target = abs(desired) * speed**2
      excess = measured_accel * direction - target
      # Steering torque has the opposite sign to curvature. Only slow a
      # rise back into this turn. Unwind and countersteer pass directly.
      rise = -steer * direction - max(0., -self.previous * direction)
      if target == 0. or excess <= 0. or start < .8:
        self.countersteer_age = math.inf
      elif steer * direction > 0. and start - target >= .1:
        self.countersteer_age = 0.
      elif rise > 0. and self.countersteer_age < .40:
        # Taper the reduction to zero as either the turn or error settles.
        reduction = min(.30, .97 * rise, 2.5 * excess, 1.5 * (start - target), 3. * (.40 - self.countersteer_age))
        steer += direction * max(0., reduction)

    self.countersteer_age += DT_CTRL
    self.curvatures.append(desired)
    self.previous = steer
    return steer


class SteeringErrorFilter:
  """Reject small oscillations in wheel-derived acceleration at 100 Hz."""

  def __init__(self):
    self.errors = deque(maxlen=5)

  def update(self, error, eligible, window=5):
    # A single wheel-angle increment can cross the setpoint. Resetting
    # at every crossing sent that step straight to both P and friction.
    # Use three samples in town and five at speed (10 or 20 ms mean
    # age). Keep feedforward immediate. Reset on maneuvers or jumps.
    if not eligible or not abs(error) < .10:
      self.errors.clear()
      return error
    if self.errors and abs(error - self.errors[-1]) >= .05:
      self.errors.clear()
    self.errors.append(error)
    while len(self.errors) > window:
      self.errors.popleft()
    mean = sum(self.errors) / len(self.errors)
    # A stale sign must never command torque against the current error.
    limited = error + max(-.02, min(.02, mean - error))
    return limited if error * limited > 0. else 0.


class FrogPilotCamryTorque(LatControl):
  def __init__(self, CP, CI):
    super().__init__(CP, CI)
    self.dt = DT_CTRL
    self.torque_params = CP.lateralTuning.torque
    # FrogPilot's linear Toyota tuning uses ki=0.3; the host's legacy controller uses 0.1.
    self.pid = PIDController(self.torque_params.kp, 0.3, rate=1/self.dt)
    self.stock_delay = CP.steerActuatorDelay + 0.2
    self.stock_factor = self.torque_params.latAccelFactor
    self.stock_friction = self.torque_params.friction
    self.using_adjusted_tune = False
    self.update_limits()
    self.steering_angle_deadzone_deg = self.torque_params.steeringAngleDeadzoneDeg
    self.LATACCEL_REQUEST_BUFFER_NUM_FRAMES = int(1 / self.dt)
    self._reset_history()

  def _reset_history(self):
    self._was_active = False
    self.rebound = SteeringRebound()
    self.curve_exit = CurveExit()
    self.error_filter = SteeringErrorFilter()
    self.traffic_filter = SteeringErrorFilter()
    self.traffic_speed = None
    self.model_samples = deque(maxlen=5)
    self.straight_samples = deque(maxlen=15)
    self.base_demand = None
    self.driver_hold_frames = 0
    self.driver_direction = 0.
    self.return_limit = None
    size = self.LATACCEL_REQUEST_BUFFER_NUM_FRAMES
    self.requested_lateral_accel_buffer = deque([0.] * size, maxlen=size)
    self.previous_measurement = None
    self.measurement_rate_filter = FirstOrderFilter(0.0, 1 / (2 * np.pi * (MAX_LAT_JERK_UP - 0.5)), self.dt)

  def reset(self):
    super().reset()
    self.pid.reset()
    # controlsd resets on every inactive tick. Drop the last session's
    # samples once, preserving the live tune and its torque limits.
    if self._was_active:
      self._reset_history()

  def update_live_torque_params(self, latAccelFactor, latAccelOffset, friction):
    if not all(math.isfinite(value) for value in (latAccelFactor, latAccelOffset, friction)) or latAccelFactor <= 0. or friction < 0.:
      return
    self.torque_params.latAccelFactor = latAccelFactor
    self.torque_params.latAccelOffset = latAccelOffset
    self.torque_params.friction = friction
    self.update_limits()

  def update_limits(self):
    limit = self.steer_max * self.torque_params.latAccelFactor
    self.pid.set_limits(limit, -limit)

  def delay(self, sm):
    # The pinned models share FrogPilot's default 0.1 s output smoothing.
    estimate = sm['liveDelay'].lateralDelay
    if sm.seen['liveDelay'] and sm.alive['liveDelay'] and sm.valid['liveDelay'] and math.isfinite(estimate) and 0. < estimate <= 1.:
      return estimate + 0.1
    return self.stock_delay + 0.1

  def update_tune(self, sm, toggles):
    tune = sm['liveTorqueParameters']
    if sm.all_checks(['liveTorqueParameters']) and ((tune.useParams and not toggles.force_auto_tune_off) or toggles.force_auto_tune):
      self.update_live_torque_params(tune.latAccelFactorFiltered, tune.latAccelOffsetFiltered, tune.frictionCoefficientFiltered)
      self.using_adjusted_tune = True
    elif (not tune.useParams and self.using_adjusted_tune and not toggles.force_auto_tune) or toggles.use_custom_steer_friction or toggles.use_custom_lat_accel_factor:
      self.update_live_torque_params(toggles.steer_lat_accel_factor if toggles.use_custom_lat_accel_factor else self.stock_factor,
                                     0., toggles.steer_friction if toggles.use_custom_steer_friction else self.stock_friction)
      self.using_adjusted_tune = toggles.use_custom_steer_friction or toggles.use_custom_lat_accel_factor

  def yield_to_driver(self, steer, active, CS, delay):
    # Retain RagePilot's Toyota driver-override direction and release hold.
    if not active:
      self.driver_hold_frames = 0
      self.return_limit = None
      self.driver_direction = 0.
      return 0.
    if CS.steeringPressed:
      self.return_limit = None
      self.driver_direction = np.sign(CS.steeringTorque) if math.isfinite(CS.steeringTorque) else 0.
      self.driver_hold_frames = max(1, min(self.LATACCEL_REQUEST_BUFFER_NUM_FRAMES, int(delay / self.dt)))
    if self.driver_hold_frames:
      if not CS.steeringPressed:
        self.driver_hold_frames -= 1
      if steer * self.driver_direction <= 0.:
        self.pid.i = 0.
        if not self.driver_hold_frames and self.driver_direction and CS.vEgo >= 5.:
          self.return_limit = 0.
        return 0.
    if self.return_limit is not None:
      # Only ramp an opposing request following an actual zero hold.
      # Match Toyota's 15/1500 per control tick without extending the hold.
      if steer * self.driver_direction < 0. and CS.vEgo >= 5.:
        self.return_limit += self.dt
        if abs(steer) > self.return_limit:
          return math.copysign(self.return_limit, steer)
      self.return_limit = None
    return steer

  def update(self, active, CS, VM, params, steer_limited_by_safety, desired_curvature, curvature_limited, lat_delay, llk, model_data, frogpilot_toggles, *, centering=False, fresh_inputs=False, lane_reference=False, ordinary_lane=False, centering_error=0.):
    pid_log = log.ControlsState.LateralTorqueState.new_message()
    # At city speeds the low-speed gain amplifies small wheel and model
    # increments. On a nearly straight road they can trip the steering
    # feedback check on each new model frame and reset a centering ramp.
    # A lane reference owns the bend as well as the return to center.
    # The model must not switch torque filtering on or off underneath it.
    base = desired_curvature if lane_reference and centering else getattr(getattr(model_data, 'action', None), 'desiredCurvature', 0.)
    probs = getattr(model_data, 'laneLineProbs', ())
    # Preserve the same torque filtering while following the ordinary lane,
    # including when another vehicle enters either blind spot.
    ordinary = ordinary_lane and lane_reference and centering
    sides_clear = not (getattr(CS, 'leftBlindspot', True) or getattr(CS, 'rightBlindspot', True))
    gentle = (22. <= CS.vEgo <= 35. and len(probs) >= 3 and .90 <= probs[1] <= 1. and .90 <= probs[2] <= 1.
              and (ordinary or sides_clear)
              and base is not None and desired_curvature*base > 0. and abs(desired_curvature) <= abs(base)
              and abs(base) <= .0015 and abs(base)*CS.vEgo**2 <= 1.)
    steady = (active and 2. <= CS.vEgo <= 35. and not curvature_limited and
              getattr(CS, 'canValid', False) and not (CS.steerFaultTemporary or CS.steerFaultPermanent) and
              (gentle or abs(desired_curvature)*CS.vEgo**2 <= (.5 if CS.vEgo >= 22. else .25)) and abs(getattr(CS, 'steeringRateDeg', math.inf)) <= 6. and
              not (CS.steeringPressed or self.driver_hold_frames or self.return_limit is not None) and
              not (CS.leftBlinker or CS.rightBlinker or CS.brakePressed or
                   # Keep the filter while the lane steers through a press.
                   (CS.gasPressed and not ordinary)) and
              model_data is not None and str(model_data.meta.laneChangeState) == 'off' and str(model_data.meta.turnDirection) == 'none')
    # Restrict this smoothing to unmodified model requests on gentle roads.
    # The stronger two-line case already has its own feedback filter.
    model_only = (fresh_inputs and steady and 8. <= CS.vEgo < 22. and not centering and len(probs) >= 3 and
                  0. <= probs[1] <= 1. and 0. <= probs[2] <= 1. and min(probs[1], probs[2]) < .85 <= max(probs[1], probs[2]) and
                  sides_clear and
                  getattr(CS, 'gearShifter', None) == 'drive' and not getattr(CS, 'standstill', True) and
                  base is not None and abs(desired_curvature - base) < 1e-9 and abs(base) <= .0015)
    if steady and CS.vEgo < 22.:
      probs = getattr(model_data, 'laneLineProbs', ())
      steady = (len(probs) >= 3 and .85 <= probs[1] <= 1. and .85 <= probs[2] <= 1. and
                (ordinary or not (getattr(CS, 'leftBlindspot', False) or getattr(CS, 'rightBlindspot', False))))
    if steady and CS.vEgo < 8.:
      steady = (getattr(CS, 'gearShifter', None) == 'drive' and not getattr(CS, 'standstill', True) and
                min(probs[1], probs[2]) >= .90 and abs(desired_curvature) <= .004)
      # A speed discontinuity invalidates the stored acceleration samples.
      if self.traffic_speed is not None and abs(CS.vEgo - self.traffic_speed) > .5:
        steady = False
    self.traffic_speed = CS.vEgo if steady and CS.vEgo < 8. else None
    highway = steady and CS.vEgo >= 22.
    if highway:
      probs = getattr(model_data, 'laneLineProbs', ())
      highway = (len(probs) >= 3 and .90 <= probs[1] <= 1. and .90 <= probs[2] <= 1. and
                 (ordinary or sides_clear))
    # Spread small 20 Hz changes in model curvature across the 100 Hz
    # steering loop. Never store the midpoint correction or wheel feedback.
    tracking = (not lane_reference and centering and steady and CS.vEgo >= 12. and base is not None and math.isfinite(base)
                and abs(base)*CS.vEgo**2 <= .5 and (CS.vEgo < 22. or highway))
    straight = tracking and abs(base)*CS.vEgo**2 <= .12 and abs(base) <= .00065
    samples = self.straight_samples if straight else self.model_samples
    # Discard the other history on turn entry or exit. On a straight,
    # use up to 15 ticks (70 ms mean delay), on a gentle bend at most 5.
    if straight:
      self.model_samples.clear()
    else:
      self.straight_samples.clear()
    model_delta = 0.
    if tracking:
      step_limit = .04 if highway or straight else .01
      if samples and abs(base - samples[-1])*CS.vEgo**2 >= step_limit:
        samples.clear()
      samples.append(base)
      delta = (sum(samples) / len(samples) - base) * CS.vEgo**2
      # Allow the existing average to cover an alternating near-zero
      # model step. Keep the tighter bound for a one-sided turn.
      limit = .03 if highway and straight and max(samples) > 0. > min(samples) else .02
      model_delta = max(-limit, min(limit, delta))
    else:
      samples.clear()
    if not active:
      self.reset()
      exiting, measurement = False, 0.
      output_torque = 0.0
      pid_log.active = False
    else:
      self._was_active = True
      measured_curvature = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), CS.vEgo, params.roll)
      roll_compensation = params.roll * ACCELERATION_DUE_TO_GRAVITY
      curvature_deadzone = abs(VM.calc_curvature(math.radians(self.steering_angle_deadzone_deg), CS.vEgo, 0.0))
      lateral_accel_deadzone = curvature_deadzone * CS.vEgo ** 2

      delay_frames = int(np.clip(lat_delay / self.dt, 1, self.LATACCEL_REQUEST_BUFFER_NUM_FRAMES))
      expected_lateral_accel = self.requested_lateral_accel_buffer[-delay_frames]
      # TODO factor out lateral jerk from error to later replace it with delay independent alternative
      future_desired_lateral_accel = desired_curvature * CS.vEgo ** 2
      self.requested_lateral_accel_buffer.append(future_desired_lateral_accel)
      gravity_adjusted_future_lateral_accel = future_desired_lateral_accel - roll_compensation
      desired_lateral_jerk = (future_desired_lateral_accel - expected_lateral_accel) / lat_delay

      measurement = measured_curvature * CS.vEgo ** 2
      delta = 0. if self.previous_measurement is None else measurement - self.previous_measurement
      measurement_rate = self.measurement_rate_filter.update(delta / self.dt)
      self.previous_measurement = measurement

      low_speed_factor = (np.interp(CS.vEgo, LOW_SPEED_X, LOW_SPEED_Y) / max(CS.vEgo, MIN_SPEED)) ** 2
      setpoint = lat_delay * desired_lateral_jerk + expected_lateral_accel
      traffic = steady and CS.vEgo < 8.
      # Below 8 m/s smooth only the model's 20 Hz steps. Wheel feedback
      # and the addition or removal of a centering trim stay immediate.
      model_target = getattr(getattr(model_data, 'action', None), 'desiredCurvature', None) if traffic else None
      traffic = model_target is not None and math.isfinite(model_target) and abs(model_target) <= .004
      base = model_target * CS.vEgo**2 if traffic else 0.
      crawl = traffic and CS.vEgo < 5.
      target = self.traffic_filter.update(base, traffic, 3)
      # Use the small filtered model step in the error as well as
      # feedforward on steady freeway bends. The wheel and current
      # midpoint correction stay outside the model history.
      raw_error = setpoint - measurement + (model_delta if straight or (tracking and highway) else 0.)
      error = self.error_filter.update(raw_error, steady and CS.vEgo >= 8., 3 if CS.vEgo < 22. else 5)
      if traffic:
        # At walking speeds the proportional gain can turn a single
        # camera update into several Toyota command steps. Spread only
        # the model change over three ticks, with a 2% proportional cap
        # below 5 m/s and the original 1% cap above it.
        allowance = (.02 if crawl else .01) * self.torque_params.latAccelFactor / (self.torque_params.kp + low_speed_factor)
        error += max(-allowance, min(allowance, target - base))
        if error * raw_error <= 0.:
          error = 0.
      error_lsf = error + low_speed_factor / self.torque_params.kp * error

      # do error correction in lateral acceleration space, convert at end to handle non-linear torque responses correctly
      pid_log.error = float(error_lsf)
      ff = gravity_adjusted_future_lateral_accel
      # Isolate the model contribution to feedforward. Share one model
      # step over two ticks without filtering the measured wheel or trim.
      prior = self.base_demand
      smooth = not lane_reference and (highway or (steady and 8. <= CS.vEgo < 22.))
      base_curve = getattr(getattr(model_data, 'action', None), 'desiredCurvature', None) if smooth else None
      self.base_demand = base_curve if base_curve is not None and math.isfinite(base_curve) else None
      if len(samples) >= 2:
        # On a bend keep the sign of the current feedforward. Large
        # changes and the first tick still take the normal path below.
        filtered = ff + model_delta
        ff = filtered if straight or ff * filtered > 0. else 0.
      elif self.base_demand is not None and prior is not None:
        change = (self.base_demand - prior)*CS.vEgo**2
        if 0. < abs(change) < .04 and change*ff > 0.:
          ff -= math.copysign(min(abs(ff), .5*abs(change), .04-abs(change)), ff)
      # latAccelOffset corrects roll compensation bias from device roll misalignment relative to car roll
      ff -= self.torque_params.latAccelOffset
      # TODO jerk is weighted by lat_delay for legacy reasons, but should be made independent of it
      ff += get_friction(error, lateral_accel_deadzone, FRICTION_THRESHOLD, self.torque_params, True) * self.torque_params.latAccelFactor

      # During a ramp, the general limit flag also covers requests still in
      # flight. Only count an unmet centering demand when both the current
      # request and the request due now call for more in the same direction.
      correcting = (centering_error * raw_error > 0. and centering_error * error_lsf > 0. and
                    centering_error * expected_lateral_accel > 0. and centering_error * (expected_lateral_accel - measurement) > 0.)
      # A driver press can leave a delayed zero hold after the sensor returns
      # to neutral. Do not build integral against a command that can still
      # be suppressed by yield_to_driver, including the last held tick.
      freeze_integrator = ((steer_limited_by_safety and not correcting) or CS.steeringPressed or self.driver_hold_frames > 0 or
                           self.return_limit is not None or CS.vEgo < 5.)
      output_lataccel = self.pid.update(pid_log.error,
                                       -measurement_rate,
                                        feedforward=ff,
                                        speed=CS.vEgo,
                                        freeze_integrator=freeze_integrator)
      output_torque = output_lataccel / self.torque_params.latAccelFactor

      exiting = (8. <= CS.vEgo <= 18. and not curvature_limited and getattr(CS, 'canValid', False) and
                 not (CS.steerFaultTemporary or CS.steerFaultPermanent or CS.steeringPressed or self.driver_hold_frames or
                      self.return_limit is not None or CS.leftBlinker or CS.rightBlinker or CS.brakePressed) and
                 model_data is not None and str(model_data.meta.laneChangeState) == 'off')

      pid_log.active = True
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      pid_log.d = float(self.pid.d)
      pid_log.f = float(self.pid.f)
      pid_log.output = float(-output_torque)  # TODO: log lat accel?
      pid_log.actualLateralAccel = float(measurement)
      pid_log.desiredLateralAccel = float(setpoint)
      pid_log.saturated = bool(self._check_saturation(self.steer_max - abs(output_torque) < 1e-3, CS, steer_limited_by_safety, curvature_limited))

    # TODO left is positive in this convention
    steer = self.curve_exit.update(-output_torque, desired_curvature, measurement, CS.vEgo, exiting)
    steer = self.rebound.update(steer, steady and CS.vEgo >= 22.)
    steer = self.rebound.damp_increase(steer, highway)
    steer = self.rebound.split_increase(steer, highway and self.base_demand is not None)
    # In traffic even a single small increase can repeatedly interrupt
    # a new correction. Use the same validity checks as the model filter.
    model_curve = getattr(getattr(model_data, 'action', None), 'desiredCurvature', None)
    low_speed = (steady and CS.vEgo < 12. and min(probs[1], probs[2]) >= .90
                 and getattr(CS, 'gearShifter', None) == 'drive' and not getattr(CS, 'standstill', True)
                 and model_curve is not None and math.isfinite(model_curve) and abs(model_curve) <= .0015)
    # Pace releases only on verified freeway midpoints with an active
    # correction. Keep the existing low-speed response unchanged.
    correcting = tracking and highway and desired_curvature != model_curve
    steer = self.rebound.limit_rise(steer, (tracking and highway) or low_speed, centering=correcting)
    steer = self.rebound.smooth_city_rise(steer, model_only)
    steer = self.yield_to_driver(steer, active, CS, lat_delay)
    pid_log.output = float(steer)
    return float(steer), 0.0, pid_log
