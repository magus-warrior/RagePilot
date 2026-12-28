import math

from cereal import car, log
from openpilot.common.conversions import Conversions as CV
from openpilot.common.numpy_fast import clip, interp
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.vehicle_model import ACCELERATION_DUE_TO_GRAVITY

# WARNING: this value was determined based on the model's training distribution,
#          model predictions above this speed can be unpredictable
# V_CRUISE's are in kph
V_CRUISE_MIN = 8
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255
V_CRUISE_INITIAL = 40
V_CRUISE_INITIAL_EXPERIMENTAL_MODE = 105
IMPERIAL_INCREMENT = round(CV.MPH_TO_KPH, 1)  # round here to avoid rounding errors incrementing set speed
# Cluster and PCM set speeds arrive on separate CAN messages. A difference
# larger than a five-mph cruise step is not a cluster calibration.
MAX_PCM_CLUSTER_GAP_KPH = 5 * CV.MPH_TO_KPH

MIN_SPEED = 1.0
CONTROL_N = 17
CAR_ROTATION_RADIUS = 0.0
# This is a turn radius smaller than most cars can achieve
MAX_CURVATURE = 0.2

# ISO lateral motion limits
MAX_LATERAL_JERK = 5.0  # m/s^3
MAX_LATERAL_ACCEL_NO_ROLL = 3.0  # m/s^2
MAX_VEL_ERR = 5.0

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
CRUISE_LONG_PRESS = 50
CRUISE_NEAREST_FUNC = {
  ButtonType.accelCruise: math.ceil,
  ButtonType.decelCruise: math.floor,
}
CRUISE_INTERVAL_SIGN = {
  ButtonType.accelCruise: +1,
  ButtonType.decelCruise: -1,
}


def posted_cruise_target(plan, is_metric):
  """Return the accepted posted limit and offset-adjusted MAX in km/h."""
  if plan is None or plan.speedLimitChanged or plan.slcSpeedLimitSource not in ("Map Data", "Dashboard", "Navigation"):
    return None
  limit = plan.slcSpeedLimit
  candidate = plan.unconfirmedSlcSpeedLimit
  if not (1 < limit <= V_CRUISE_MAX * CV.KPH_TO_MS and math.isfinite(candidate)):
    return None
  # Both 40 km/h from navigation and 25 mph from the dash read as 25 on
  # an imperial sign. Changing sources in that zone must preserve the MAX.
  units = CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH
  posted = round(limit * units)
  if round(candidate * units) != posted:
    return None
  posted_kph = posted * (1. if is_metric else CV.MPH_TO_KPH)
  target = posted_kph + plan.slcSpeedLimitOffset * CV.MS_TO_KPH
  if not math.isfinite(target) or target <= 0:
    return None
  return round(posted_kph, 1), clip(round(target, 1), V_CRUISE_MIN, V_CRUISE_MAX)


def toyota_sign_controls_max(CP, toggles):
  return (getattr(toggles, "speed_limit_controller", False) and CP.carName == "toyota"
          and CP.pcmCruise and CP.openpilotLongitudinalControl)


class VCruiseHelper:
  def __init__(self, CP):
    self.CP = CP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.v_cruise_kph_last = 0
    self.last_posted_target = None
    self.pcm_limit_max_kph = None
    self.manual_max_kph = None
    self.pcm_cluster_correction_kph = 0.
    self.button_timers = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0}
    self.button_change_states = {btn: {"standstill": False, "enabled": False} for btn in self.button_timers}

  @property
  def v_cruise_initialized(self):
    return self.v_cruise_kph != V_CRUISE_UNSET

  def update_v_cruise(self, CS, enabled, is_metric, speed_limit_changed, frogpilot_toggles, posted_target=None):
    self.v_cruise_kph_last = self.v_cruise_kph
    # A manual ceiling belongs to this engagement only. It never raises the
    # target above the Toyota set speed when sign control is disabled.
    if self.manual_max_kph is not None:
      if frogpilot_toggles.speed_limit_controller or not (enabled and CS.cruiseState.available and CS.cruiseState.enabled):
        self.manual_max_kph = None
      else:
        stock = CS.cruiseState.speed * CV.MS_TO_KPH
        if not CS.canValid or not 0 < stock < V_CRUISE_UNSET:
          self.update_button_timers(CS, False)
          return
        self.v_cruise_kph = self.manual_max_kph
        self._update_v_cruise_buttons(CS, True, is_metric, False, frogpilot_toggles)
        self.update_button_timers(CS, True)
        self.manual_max_kph = min(stock, self.v_cruise_kph)
        self.v_cruise_kph = self.v_cruise_cluster_kph = self.manual_max_kph
        return
    if toyota_sign_controls_max(self.CP, frogpilot_toggles):
      self._update_toyota_sign_max(CS, enabled, is_metric, speed_limit_changed, frogpilot_toggles, posted_target)
      return

    follow_limits = enabled and self.CP.openpilotLongitudinalControl and frogpilot_toggles.speed_limit_controller
    if not follow_limits:
      self.last_posted_target = None
      self.pcm_limit_max_kph = None

    buttons_enabled = enabled and (not self.CP.pcmCruise or (CS.canValid and CS.cruiseState.enabled))
    if self.pcm_limit_max_kph is not None and not CS.canValid:
      self.update_button_timers(CS, False)
      return

    if not CS.cruiseState.available:
      self.v_cruise_kph = self.v_cruise_cluster_kph = V_CRUISE_UNSET
      self.update_button_timers(CS, False)
      return

    if self.CP.pcmCruise and self.pcm_limit_max_kph is None:
      stock = CS.cruiseState.speed * CV.MS_TO_KPH
      cluster = CS.cruiseState.speedCluster * CV.MS_TO_KPH
      if not 0 < stock < V_CRUISE_UNSET:
        self.v_cruise_kph = self.v_cruise_cluster_kph = V_CRUISE_UNSET
        self.update_button_timers(CS, False)
        return
      self.v_cruise_kph = stock
      self.v_cruise_cluster_kph = cluster if 0 < cluster < V_CRUISE_UNSET else stock
    else:
      # Once the sign owns a PCM MAX, only the driver's buttons and a newly
      # accepted sign change it. The ECU can re-broadcast a different set speed.
      if self.pcm_limit_max_kph is not None:
        self.v_cruise_kph = self.pcm_limit_max_kph
      self._update_v_cruise_buttons(CS, buttons_enabled, is_metric, speed_limit_changed, frogpilot_toggles)
      self.v_cruise_cluster_kph = self.v_cruise_kph
    self.update_button_timers(CS, buttons_enabled)

    if (follow_limits and CS.canValid and (not self.CP.pcmCruise or CS.cruiseState.enabled)
        and 0 < self.v_cruise_cluster_kph < V_CRUISE_UNSET and posted_target is not None
        and posted_target != self.last_posted_target):
      if self.CP.pcmCruise and self.pcm_limit_max_kph is None:
        if abs(self.v_cruise_cluster_kph - self.v_cruise_kph) > MAX_PCM_CLUSTER_GAP_KPH:
          self.v_cruise_cluster_kph = min(self.v_cruise_kph, self.v_cruise_cluster_kph)
        self.pcm_cluster_correction_kph = max(0., self.v_cruise_cluster_kph - self.v_cruise_kph)
      target = posted_target[1]
      if self.last_posted_target is not None or self.v_cruise_cluster_kph < target - 0.05:
        self.v_cruise_cluster_kph = target
      self.last_posted_target = posted_target

    if self.CP.pcmCruise and self.last_posted_target is not None:
      self.pcm_limit_max_kph = self.v_cruise_cluster_kph
      self.v_cruise_kph = max(V_CRUISE_MIN, self.pcm_limit_max_kph - self.pcm_cluster_correction_kph)
    elif not self.CP.pcmCruise:
      self.v_cruise_kph = self.v_cruise_cluster_kph

  def _update_toyota_sign_max(self, CS, enabled, is_metric, speed_limit_changed, toggles, posted_target):
    valid = CS.canValid and CS.cruiseState.available and math.isfinite(CS.vEgo)
    engaged = valid and enabled and CS.cruiseState.enabled
    if not enabled and self.last_posted_target is None:
      self.pcm_limit_max_kph = None

    new_sign = valid and posted_target is not None and posted_target != self.last_posted_target
    if new_sign:
      self.v_cruise_kph = posted_target[1]
      self.last_posted_target = posted_target
    elif self.pcm_limit_max_kph is not None:
      self.v_cruise_kph = self.pcm_limit_max_kph
    else:
      # Preview measured road speed before engagement and hold it until a sign arrives.
      self.v_cruise_kph = clip(CS.vEgo * CV.MS_TO_KPH, 0., V_CRUISE_MAX) if valid else 0.

    buttons_enabled = engaged and self.pcm_limit_max_kph is not None and not (new_sign or speed_limit_changed)
    self._update_v_cruise_buttons(CS, buttons_enabled, is_metric, speed_limit_changed, toggles)
    self.update_button_timers(CS, buttons_enabled)
    if engaged or self.last_posted_target is not None:
      self.pcm_limit_max_kph = self.v_cruise_kph
    self.v_cruise_cluster_kph = self.v_cruise_kph

  def _update_v_cruise_buttons(self, CS, enabled, is_metric, speed_limit_changed, frogpilot_toggles):
    # handle button presses. TODO: this should be in state_control, but a decelCruise press
    # would have the effect of both enabling and changing speed is checked after the state transition
    if not enabled:
      return

    long_press = False
    button_type = None

    v_cruise_delta = 1. if is_metric else IMPERIAL_INCREMENT

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers and self.button_timers[b.type.raw] and not b.pressed:
        if self.button_timers[b.type.raw] > CRUISE_LONG_PRESS:
          return  # end long press
        button_type = b.type.raw
        break
    else:
      for k in self.button_timers.keys():
        if self.button_timers[k] and self.button_timers[k] % CRUISE_LONG_PRESS == 0:
          button_type = k
          long_press = True
          break

    if button_type is None:
      return

    # Don't adjust speed when pressing to confirm/deny speed limits
    if speed_limit_changed:
      return

    # Don't adjust speed when pressing resume to exit standstill
    cruise_standstill = self.button_change_states[button_type]["standstill"] or CS.cruiseState.standstill
    if button_type == ButtonType.accelCruise and cruise_standstill:
      return

    # Don't adjust speed if we've enabled since the button was depressed (some ports enable on rising edge)
    if not self.button_change_states[button_type]["enabled"]:
      return

    v_cruise_delta_interval = frogpilot_toggles.custom_cruise_increase_long if long_press else frogpilot_toggles.custom_cruise_increase
    v_cruise_delta = v_cruise_delta * v_cruise_delta_interval
    if v_cruise_delta_interval % 5 == 0 and self.v_cruise_kph % v_cruise_delta != 0:  # partial interval
      self.v_cruise_kph = CRUISE_NEAREST_FUNC[button_type](self.v_cruise_kph / v_cruise_delta) * v_cruise_delta
    else:
      self.v_cruise_kph += v_cruise_delta * CRUISE_INTERVAL_SIGN[button_type]

    v_cruise_offset = (frogpilot_toggles.set_speed_offset * CRUISE_INTERVAL_SIGN[button_type]) if long_press else 0
    if v_cruise_offset < 0:
      v_cruise_offset = frogpilot_toggles.set_speed_offset - v_cruise_delta
    self.v_cruise_kph += v_cruise_offset

    # If set is pressed while overriding, clip cruise speed to minimum of vEgo
    if CS.gasPressed and button_type in (ButtonType.decelCruise, ButtonType.setCruise):
      self.v_cruise_kph = max(self.v_cruise_kph, CS.vEgo * CV.MS_TO_KPH)

    self.v_cruise_kph = clip(round(self.v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX)

  def update_button_timers(self, CS, enabled):
    if not enabled:
      for button in self.button_timers:
        self.button_timers[button] = 0
        self.button_change_states[button]["enabled"] = False
      return
    # increment timer for buttons still pressed
    for k in self.button_timers:
      if self.button_timers[k] > 0:
        self.button_timers[k] += 1

    for b in CS.buttonEvents:
      if b.type.raw in self.button_timers:
        # Start/end timer and store current state on change of button pressed
        self.button_timers[b.type.raw] = 1 if b.pressed else 0
        self.button_change_states[b.type.raw] = {"standstill": CS.cruiseState.standstill, "enabled": enabled}

  def initialize_v_cruise(self, CS, experimental_mode: bool, desired_speed_limit, frogpilot_toggles) -> None:
    # initializing is handled by the PCM
    if self.CP.pcmCruise:
      return

    initial = V_CRUISE_INITIAL_EXPERIMENTAL_MODE if experimental_mode and not frogpilot_toggles.conditional_experimental_mode else V_CRUISE_INITIAL

    # 250kph or above probably means we never had a set speed
    if any(b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for b in CS.buttonEvents) and self.v_cruise_kph_last < 250:
      self.v_cruise_kph = self.v_cruise_kph_last
    else:
      if desired_speed_limit != 0 and frogpilot_toggles.set_speed_limit:
        self.v_cruise_kph = int(round(desired_speed_limit * CV.MS_TO_KPH))
      else:
        self.v_cruise_kph = int(round(clip(CS.vEgo * CV.MS_TO_KPH, initial, V_CRUISE_MAX)))

    self.v_cruise_cluster_kph = self.v_cruise_kph


def apply_deadzone(error, deadzone):
  if error > deadzone:
    error -= deadzone
  elif error < - deadzone:
    error += deadzone
  else:
    error = 0.
  return error


def apply_center_deadzone(error, deadzone):
  if (error > - deadzone) and (error < deadzone):
    error = 0.
  return error


def rate_limit(new_value, last_value, dw_step, up_step):
  return clip(new_value, last_value + dw_step, last_value + up_step)


def _clip_with_limit(value, lower, upper):
  clipped_value = float(clip(value, lower, upper))
  return clipped_value, clipped_value != value


def clip_curvature(v_ego, prev_curvature, new_curvature, planner_curves, roll=0.0) -> tuple[float, bool]:
  """Limit commanded curvature by lateral jerk and roll-aware lateral acceleration."""
  v_ego = max(MIN_SPEED, v_ego)
  max_curvature_rate = MAX_LATERAL_JERK / (v_ego ** 2)  # inexact calculation, see openpilot#24755
  new_curvature = clip(new_curvature,
                       prev_curvature - max_curvature_rate * DT_CTRL,
                       prev_curvature + max_curvature_rate * DT_CTRL)

  # Road roll contributes to the vehicle's measured lateral acceleration. Shift
  # both bounds by that component so the commanded tire acceleration remains
  # within the same 3 m/s^2 envelope in either turn direction.
  roll_compensation = roll * ACCELERATION_DUE_TO_GRAVITY
  min_lateral_accel = -MAX_LATERAL_ACCEL_NO_ROLL + roll_compensation
  max_lateral_accel = MAX_LATERAL_ACCEL_NO_ROLL + roll_compensation
  new_curvature, limited_acceleration = _clip_with_limit(
    new_curvature,
    min_lateral_accel / (v_ego ** 2),
    max_lateral_accel / (v_ego ** 2),
  )

  # Preserve FrogPilot's planner-curvature-specific static curvature guard.
  limited_static_curvature = False
  if planner_curves:
    new_curvature, limited_static_curvature = _clip_with_limit(new_curvature, -MAX_CURVATURE, MAX_CURVATURE)

  # As upstream does, don't report normal jerk-rate limiting as saturation.
  return float(new_curvature), limited_acceleration or limited_static_curvature


def get_friction(lateral_accel_error: float, lateral_accel_deadzone: float, friction_threshold: float,
                 torque_params: car.CarParams.LateralTorqueTuning, friction_compensation: bool) -> float:
  friction_interp = interp(
    apply_center_deadzone(lateral_accel_error, lateral_accel_deadzone),
    [-friction_threshold, friction_threshold],
    [-torque_params.friction, torque_params.friction]
  )
  friction = float(friction_interp) if friction_compensation else 0.0
  return friction


def get_speed_error(modelV2: log.ModelDataV2, v_ego: float) -> float:
  # ToDo: Try relative error, and absolute speed
  if len(modelV2.temporalPose.trans):
    vel_err = clip(modelV2.temporalPose.trans[0] - v_ego, -MAX_VEL_ERR, MAX_VEL_ERR)
    return float(vel_err)
  return 0.0
