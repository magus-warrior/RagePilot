#!/usr/bin/env python3
import math
import time
from typing import NamedTuple

import numpy as np
from openpilot.common.numpy_fast import clip, interp

import cereal.messaging as messaging
from cereal import log
from openpilot.common.conversions import Conversions as CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.simple_kalman import KF1D
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, STOP_DISTANCE, MAX_MOVING_COMFORT_REDUCTION, COMFORT_BRAKE, closing_brake_at, desired_follow_distance
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC, LEAD_ACCEL_TAU
from openpilot.selfdrive.controls.lib.drive_helpers import V_CRUISE_MAX, V_CRUISE_UNSET, CONTROL_N, get_speed_error, toyota_sign_controls_max
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.frogpilot.controls.lib.auto_traffic_mode import blend_traffic_mode_value
from openpilot.selfdrive.frogpilot.controls.lib.longitudinal_features import (TRAFFIC_GAP_SPEED_RANGE, TRAFFIC_LEAD_MAX_DECEL,
                                                                          TRAFFIC_MOVING_BUFFER, TrafficLeadDeparture,
                                                                          opening_lead_relief, traffic_lead_braking_target)
from openpilot.selfdrive.frogpilot.ragepilot import RAGEPILOT_FINGERPRINT
from openpilot.selfdrive.toad_modeld.artifact import is_modern_model
from openpilot.selfdrive.toad_modeld.starpilot_long.lead_behavior import get_tracked_lead_catchup_bias
from openpilot.selfdrive.toad_modeld.action import combine_longitudinal
from openpilot.selfdrive.toad_modeld.longitudinal import LongitudinalCoordinator, coordination_enabled
from openpilot.selfdrive.toad_modeld.starpilot_response import ThrottlePermission, starpilot_longitudinal_planner_enabled

LON_MPC_STEP = 0.2  # first step is 0.2s
A_CRUISE_MIN = -1.2
A_CRUISE_MAX_VALS = [1.6, 1.2, 0.8, 0.6]
A_CRUISE_MAX_BP = [0., 10.0, 25., 40.]
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]
ALLOW_THROTTLE_THRESHOLD = 0.4
MIN_ALLOW_THROTTLE_SPEED = 2.5

# Lookup table for turns
_A_TOTAL_MAX_V = [1.7, 3.2]
_A_TOTAL_MAX_BP = [20., 40.]

# Kalman filter states enum
LEAD_KALMAN_SPEED, LEAD_KALMAN_ACCEL = 0, 1

def get_max_accel(v_ego):
  return interp(v_ego, A_CRUISE_MAX_BP, A_CRUISE_MAX_VALS)

def get_coast_accel(pitch):
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py


def should_allow_throttle(throttle_prob: float, v_ego: float) -> bool:
  # Keep creep and launches independent of the model threshold.
  return throttle_prob > ALLOW_THROTTLE_THRESHOLD or v_ego <= MIN_ALLOW_THROTTLE_SPEED


def planner_required_services(experimental_mode: bool, radarless_model: bool) -> list[str]:
  """Services actually consumed by this fork's active longitudinal-planning path."""
  services = ['carControl', 'carState', 'controlsState']
  if not experimental_mode:
    services.append('liveParameters')
  if not radarless_model:
    services.append('radarState')
  services += ['modelV2', 'frogpilotCarState', 'frogpilotPlan']
  return services


def get_planned_cruise_speed(sm, CP, toggles):
  speed = sm['frogpilotPlan'].vCruise
  if not toyota_sign_controls_max(CP, toggles):
    return speed
  # A FrogPilot plan from the previous cycle can still carry the former factory MAX.
  v_ego = sm['carState'].vEgo
  road_speed = max(0., v_ego) if math.isfinite(v_ego) else 0.
  max_kph = sm['controlsState'].vCruise
  ceiling = max_kph * CV.KPH_TO_MS if 0. <= max_kph <= V_CRUISE_MAX else road_speed
  return min(speed if math.isfinite(speed) else road_speed, ceiling)


def camry_pickup_allowance(sm, toggles, speed, cruise, angle, now, *, traffic_opening=False):
  """Additional straight-line acceleration budget for a rolling Sport launch."""
  if not (getattr(toggles, 'ragepilot_responsive_takeoff', False) and
          getattr(toggles, 'ragepilot_takeoff_style', None) == 'planner' and
          getattr(toggles, 'acceleration_profile', None) == 2 and
          getattr(toggles, 'human_acceleration', False) and not getattr(toggles, 'map_acceleration', True) and
          2. < speed < 11. and speed + 5. < cruise <= 35. and abs(angle) < 6.):
    return 0.

  services = planner_required_services(False, False)
  if not sm.all_checks(services) or not all(0 < sm.logMonoTime.get(k, 0) <= now and
                                          now - sm.logMonoTime[k] <= (1_000_000_000 if k == 'liveParameters' else 100_000_000)
                                          for k in services):
    return 0.
  cs, controls, model, fp = sm['carState'], sm['controlsState'], sm['modelV2'], sm['frogpilotPlan']
  # At a crawl a fixed curvature threshold excluded straight departures with
  # very little lateral acceleration. Keep the wheel angle and combined limit.
  curvature_limit = interp(speed, [2., 5.], [.005, .002]) if traffic_opening else .002
  if not (controls.enabled and controls.longControlState == LongCtrlState.pid and sm['carControl'].longActive and
          controls.personality == log.LongitudinalPersonality.aggressive and
          not (controls.experimentalMode or controls.forceDecel or fp.forcingStop or fp.redLight or fp.stopSignConfirmed or
               fp.mapStopActive or sm['frogpilotCarState'].forceCoast) and
          cs.canValid and cs.gearShifter == 'drive' and not cs.standstill and
          not (cs.gasPressed or cs.brakePressed or cs.brakeHoldActive or cs.parkingBrake or cs.leftBlinker or cs.rightBlinker) and
          .5 < cs.aEgo < 2.5 and model.meta.laneChangeState == 'off' and model.meta.turnDirection == 'none' and
          model.action.longitudinalValid and not model.action.shouldStop and
          1. < model.action.desiredAcceleration < 5. and abs(model.action.desiredCurvature) < curvature_limit and
          1.7 < fp.maxAcceleration <= 3. and abs(fp.vCruise - cruise) < .05):
    return 0.

  # Keep the full standstill allowance plus at least a second of travel.
  # Both published tracks must be pulling away, even if MPC selected cruise.
  radar = sm['radarState']
  # Taper at the eligibility edges so small changes in the steering angle
  # or predicted path need not remove the entire allowance in one frame.
  weight = min(1., 6. - abs(angle), (curvature_limit - abs(model.action.desiredCurvature)) / .0005,
               4. * (model.action.desiredAcceleration - 1.), cruise - speed - 5.)
  for lead in (radar.leadOne, radar.leadTwo):
    if not lead.status:
      continue
    if not (lead.radar and lead.radarTrackId >= 0 and .95 <= lead.modelProb <= 1. and abs(lead.yRel) <= 1. and
            0. < fp.tFollow <= 1. and STOP_DISTANCE + speed + 2. <= lead.dRel < 100. and
            1. < lead.vLead - speed < 10. and 0. <= lead.aLeadK < 4.):
      return 0.
    weight = min(weight, lead.vLead - speed - 1., lead.dRel - (STOP_DISTANCE + speed + 2.))
  # Recover the portion of the earlier planner's launch budget usable by
  # the Camry actuator. This is a ceiling for the solver, never a floor.
  return .30 * weight * interp(speed, [2., 3. if traffic_opening else 4., 9., 11.], [0., 1., 1., 0.])


def limit_accel_in_turns(v_ego, angle_steers, a_target, CP, *, pickup=0.):
  """
  This function returns a limited long acceleration allowed, depending on the existing lateral acceleration
  this should avoid accelerating when losing the target in turns
  """
  # FIXME: This function to calculate lateral accel is incorrect and should use the VehicleModel
  # The lookup table for turns should also be updated if we do this
  a_total_max = interp(v_ego, _A_TOTAL_MAX_BP, _A_TOTAL_MAX_V)
  a_y = v_ego ** 2 * angle_steers * CV.DEG_TO_RAD / (CP.steerRatio * CP.wheelbase)
  # Fade back to the stock turn budget before 0.3 m/s² of lateral demand.
  a_total_max += pickup * interp(abs(a_y), [.1, .3], [1., 0.])
  a_x_allowed = math.sqrt(max(a_total_max ** 2 - a_y ** 2, 0.))

  return [a_target[0], min(a_target[1], a_x_allowed)]


def get_accel_from_plan_classic(CP, speeds, accels, vEgoStopping):
  if len(speeds) == CONTROL_N:
    v_target_now = interp(DT_MDL, CONTROL_N_T_IDX, speeds)
    a_target_now = interp(DT_MDL, CONTROL_N_T_IDX, accels)

    v_target = interp(CP.longitudinalActuatorDelay + DT_MDL, CONTROL_N_T_IDX, speeds)
    if v_target != v_target_now:
      a_target = 2 * (v_target - v_target_now) / CP.longitudinalActuatorDelay - a_target_now
    else:
      a_target = a_target_now

    v_target_1sec = interp(CP.longitudinalActuatorDelay + DT_MDL + 1.0, CONTROL_N_T_IDX, speeds)
  else:
    v_target = 0.0
    v_target_1sec = 0.0
    a_target = 0.0
  should_stop = (v_target < vEgoStopping and
                 v_target_1sec < vEgoStopping)
  return a_target, should_stop


def get_accel_from_plan(speeds, accels, action_t=DT_MDL, vEgoStopping=0.05):
  if len(speeds) == CONTROL_N:
    v_now = speeds[0]
    a_now = accels[0]

    v_target = interp(action_t, CONTROL_N_T_IDX, speeds)
    a_target = 2 * (v_target - v_now) / (action_t) - a_now
    v_target_1sec = interp(action_t + 1.0, CONTROL_N_T_IDX, speeds)
  else:
    v_target = 0.0
    v_target_1sec = 0.0
    a_target = 0.0
  should_stop = (v_target < vEgoStopping and
                 v_target_1sec < vEgoStopping)
  return a_target, should_stop


def lead_kf(v_lead: float, dt: float = 0.05):
  # Lead Kalman Filter params, calculating K from A, C, Q, R requires the control library.
  # hardcoding a lookup table to compute K for values of radar_ts between 0.01s and 0.2s
  assert dt > .01 and dt < .2, "Radar time step must be between .01s and 0.2s"
  A = [[1.0, dt], [0.0, 1.0]]
  C = [1.0, 0.0]
  #Q = np.matrix([[10., 0.0], [0.0, 100.]])
  #R = 1e3
  #K = np.matrix([[ 0.05705578], [ 0.03073241]])
  dts = [dt * 0.01 for dt in range(1, 21)]
  K0 = [0.12287673, 0.14556536, 0.16522756, 0.18281627, 0.1988689,  0.21372394,
        0.22761098, 0.24069424, 0.253096,   0.26491023, 0.27621103, 0.28705801,
        0.29750003, 0.30757767, 0.31732515, 0.32677158, 0.33594201, 0.34485814,
        0.35353899, 0.36200124]
  K1 = [0.29666309, 0.29330885, 0.29042818, 0.28787125, 0.28555364, 0.28342219,
        0.28144091, 0.27958406, 0.27783249, 0.27617149, 0.27458948, 0.27307714,
        0.27162685, 0.27023228, 0.26888809, 0.26758976, 0.26633338, 0.26511557,
        0.26393339, 0.26278425]
  K = [[interp(dt, dts, K0)], [interp(dt, dts, K1)]]

  kf = KF1D([[v_lead], [0.0]], A, C, K)
  return kf


class Lead:
  def __init__(self):
    self.dRel = 0.0
    self.yRel = 0.0
    self.vLead = 0.0
    self.aLead = 0.0
    self.vLeadK = 0.0
    self.aLeadK = 0.0
    self.aLeadTau = LEAD_ACCEL_TAU
    self.prob = 0.0
    self.status = False

    self.kf: KF1D | None = None

  def reset(self):
    self.status = False
    self.kf = None
    self.aLeadTau = LEAD_ACCEL_TAU

  def update(self, dRel: float, yRel: float, vLead: float, aLead: float, prob: float):
    self.dRel = dRel
    self.yRel = yRel
    self.vLead = vLead
    self.aLead = aLead
    self.prob = prob
    self.status = True

    if self.kf is None:
      self.kf = lead_kf(self.vLead)
    else:
      self.kf.update(self.vLead)

    self.vLeadK = float(self.kf.x[LEAD_KALMAN_SPEED][0])
    self.aLeadK = float(self.kf.x[LEAD_KALMAN_ACCEL][0])

    # Learn if constant acceleration
    if abs(self.aLeadK) < 0.5:
      self.aLeadTau = LEAD_ACCEL_TAU
    else:
      self.aLeadTau *= 0.9


def radar_approach_headway(base, previous, lead, speed, blend, delay, dt):
  """StarPilot get_dynamic_t_follow for a radar approach, in seconds."""
  target = base
  closing = max(0., speed - lead.vLead)
  braking = max(0., -lead.aLeadK)
  if closing >= .75 or braking >= .2:
    room = lead.dRel - desired_follow_distance(speed, lead.vLead, base)
    if room <= max(6., .35 * speed):
      projected = closing + .5 * braking * max(delay, dt)
      time_to_gap = max(0., room) / max(.1, projected)
      urgency = .55 * clip((4.5 - time_to_gap) / 3., 0., 1.)
      urgency += .25 * min(1., closing / 6.) + .20 * min(1., braking / 2.5)
      target += .162 * urgency * (1. - blend)

  # Approach at 1 s/s and release at 0.6 s/s, never undercut the profile.
  if previous is None:
    previous = base
  return max(base, clip(target, previous - .60 * dt, previous + dt))


def matched_city_allowance(leads, speed, model_accel):
  """Use up to half a metre of confirmed surplus in the Aggressive lead cost."""
  if not (12. < speed < 18. and math.isfinite(model_accel) and model_accel > -.25):
    return 0.
  weight = min(interp(speed, [12., 14., 16., 18.], [0., 1., 1., 0.]),
               interp(model_accel, [-.25, -.05], [0., 1.]))
  for lead in leads:
    if not (freeway_radar_track(lead) is not None and abs(lead.vRel - (lead.vLead - speed)) <= .35):
      return 0.
    # Keep the entire standstill buffer and stopping differential when
    # measuring surplus. Never count an opening as additional room.
    relative = min(lead.vRel, lead.vLead - speed)
    available = lead.dRel - desired_follow_distance(speed, speed + min(0., relative), 1.)
    weight = min(weight, interp(relative, [-.35, -.10, .35, .65], [0., 1., 1., 0.]),
                 interp(lead.aLeadK, [-.15, 0., .40, .75], [0., 1., 1., 0.]),
                 clip(2. * available, 0., 1.))
  return .5 * weight


def short_gap_accel_weight(leads, speed, model_accel):
  """Scale only the positive part of the predicted lead acceleration."""
  if not (12. < speed < 18. and math.isfinite(model_accel) and model_accel < 0.):
    return 1.
  # A recent acceleration can project an opening for several seconds.
  # When both returns are inside one second and the model is slowing,
  # rely more on measured lead speed. Taper out as the gap opens.
  weight = min(interp(speed, [12., 13., 17., 18.], [0., 1., 1., 0.]),
               interp(-model_accel, [0., .25], [0., 1.]))
  for lead in leads:
    if not (freeway_radar_track(lead) is not None and lead.dRel < speed and 0. < lead.aLeadK < 3.
            and abs(lead.vRel) < 1. and abs(lead.vRel - (lead.vLead - speed)) <= .35):
      return 1.
    weight = min(weight, interp(lead.dRel / speed, [.8, 1.], [1., 0.]),
                 interp(abs(lead.vRel), [.75, 1.], [1., 0.]))
  return 1. - weight


def freeway_radar_track(lead):
  if (lead.status and lead.radar and lead.radarTrackId >= 0 and .95 <= lead.modelProb <= 1.
      and all(math.isfinite(v) for v in (lead.vLead, lead.aLeadK, lead.dRel, lead.yRel))
      and abs(lead.yRel) <= 1. and lead.dRel > 0. and lead.vLead >= 1.):
    return lead.radarTrackId
  return None


def rolling_brake_preview(leads, speed, follow, model_accel, planned):
  """Return a deceleration magnitude for the MPC history cost on a radar approach."""
  if not (12. < speed <= 35. and follow == 1. and math.isfinite(model_accel) and model_accel < .5
          and math.isfinite(planned) and leads[0].status):
    return 0.
  preview = 2.4
  rolling = interp(speed, [12., 14., 20., 22.], [0., 1., 1., 0.])
  for lead in leads:
    if not lead.status:
      continue
    if not (freeway_radar_track(lead) is not None and lead.vLead >= 2.5 and -6. < lead.aLeadK < 1.
            and abs(lead.vRel - (lead.vLead - speed)) <= .35 and abs(lead.dRel - leads[0].dRel) <= .35
            and abs(lead.yRel - leads[0].yRel) <= .25 and abs(lead.vLead - leads[0].vLead) <= .4):
      return 0.
    closing = -max(lead.vRel, lead.vLead - speed)
    room = lead.dRel - (STOP_DISTANCE + speed * follow)
    predicted = closing + .35 * max(0., -lead.aLeadK)
    approach = interp(predicted, [.05, .65], [0., 1.]) * interp(room, [0., 2.], [1., 0.])
    # A lead can already be too close and slower while its estimated
    # acceleration is returning to zero. Match speed before releasing.
    approach *= max(interp(lead.aLeadK, [-.45, -.05], [1., 0.]), interp(room, [-3., -1.], [1., 0.]))
    # During a run-up, give up surplus positive acceleration before
    # the lead itself has to brake.
    lift = interp(closing, [.05, .6], [0., 1.]) * interp(room, [-.5, .5], [1., 0.])
    lift *= min(.16, max(0., planned - max(0., model_accel, lead.aLeadK)))
    braking = approach * min(max(0., -model_accel), max(0., .65 * closing - lead.aLeadK))
    # The existing planner can track gentle speed changes. Advance the
    # reference when either the closure or the slowdown is sustained.
    urgency = interp(max(closing, -model_accel), [.65, 1.25], [0., 1.])
    # For a rapid approach, use the same relative stopping distances
    # as the MPC. A large radar range can already be inside this gap.
    rapid = 0.
    if closing > .5 and lead.aLeadK < -.15 and model_accel < -.3:
      room = lead.dRel - desired_follow_distance(speed, speed - closing, follow)
      weight = max(rolling * interp(closing, [.5, 1.5], [0., 1.]), interp(closing, [3., 5.], [0., 1.]))
      weight *= interp(room, [-3., 0.], [1., 0.])
      weight *= interp(-lead.aLeadK, [.15, .45], [0., 1.])
      rapid = weight * min(-model_accel, .35 * closing - lead.aLeadK)
      # Once braking is underway the model can lag a sustained radar
      # slowdown. Let the existing paired, rate-limited preview follow
      # measured closure within the full stopping differential.
      if (planned < -.3 and -3. < lead.aLeadK < -.8 and closing > 1.1
          and lead.dRel < speed * follow + STOP_DISTANCE + 1.):
        sustained = rolling * interp(closing, [1.1, 1.6], [0., 1.])
        sustained *= interp(lead.dRel - speed * follow - STOP_DISTANCE, [0., 1.], [1., 0.])
        sustained *= interp(-lead.aLeadK, [.8, 1.2, 2.7, 3.], [0., 1., 1., 0.])
        rapid = max(rapid, weight * sustained * (.35 * closing - lead.aLeadK))
    preview = min(preview, max(rapid, rolling * max(lift, braking * urgency)))
  return preview


class FreewayRadar(NamedTuple):
  stamp: int
  model_frame: int
  tracks: tuple
  slowing: tuple
  opening: float
  allowance: float
  surplus: float
  closing_reference: float


def braking_distance_difference(lead, speed):
  """Extra stopping distance for closure supported by both radar speed estimates."""
  if not abs(lead.vRel - (lead.vLead - speed)) <= .35:
    return 0.
  lead_speed = min(speed, max(lead.vLead, speed + lead.vRel))
  return desired_follow_distance(speed, lead_speed, 1.) - (speed + STOP_DISTANCE)


def freeway_follow_history(leads, previous_speeds, speed, follow_time, min_accel, allow_release, *, confirmed_closure):
  """Update the planner's acceleration history without moving either obstacle."""
  if not (22. <= speed <= 35. and 1. <= follow_time <= 5. and math.isfinite(min_accel) and min_accel < 0.):
    return 0., 0.
  if follow_time > 1. and not confirmed_closure:
    return 0., 0.
  braking, release = 0., float(allow_release and follow_time == 1.)
  seen = False
  for lead, last_speed in zip(leads, previous_speeds):
    if not lead.status:
      continue
    seen = True
    if freeway_radar_track(lead) is None:
      release = 0.
      continue
    # Use the entire standstill allowance here, even if the moving cost has
    # already discounted some of it. Every observed lead must be opening.
    room = lead.dRel - (follow_time * speed + STOP_DISTANCE)
    opening = lead.vLead - speed
    if room <= 0. or opening <= 0. or lead.aLeadK < 0.:
      release = 0.
    else:
      release = min(release, clip(room / .4, 0., 1.) * clip((opening + .5 * lead.aLeadK) / .15, 0., 1.))
    # When a close radar lead brakes hard, stale positive acceleration
    # must also yield. Feed the existing ramp, leaving the current node,
    # headway, acceleration limits and stopping constraints intact.
    if last_speed is not None and lead.aLeadK < -1.5 and lead.vLead < last_speed:
      # Include the model tick spent confirming the second braking observation.
      closing = clip((-(.1 + DT_MDL) * lead.aLeadK - opening) / 1.4, 0., 1.)
      # Longer settings keep their full MPC headway. Use the same urgent
      # braking distance at every setting, so a longer choice cannot turn
      # off the preview or trigger hard braking far from the lead.
      braking_room = lead.dRel - (speed + STOP_DISTANCE)
      if confirmed_closure:
        braking_room -= braking_distance_difference(lead, speed)
      near = interp(braking_room, [2., 5.], [1., 0.])
      severity = interp(-lead.aLeadK, [1.5, 3.5], [0., 1.])
      braking = min(braking, max(min_accel, -2.4) * closing * near * severity)
  scale = interp(speed, [22., 25.], [0., 1.])
  return (braking * scale, release * scale) if seen else (0., 0.)


def freeway_opening_weight(leads, speed):
  """Measure how strongly all tracked leads are pulling away beyond the full gap."""
  if not 22. < speed <= 35. or not leads[0].status:
    return 0.
  weight = interp(speed, [22., 25.], [0., 1.])
  for lead in leads:
    if not lead.status:
      continue
    if not (freeway_radar_track(lead) is not None and 0. <= lead.aLeadK < 3.
            and lead.vLead > speed and 0. < lead.vRel < 4.
            and abs(lead.vRel - (lead.vLead - speed)) <= .3):
      return 0.
    surplus = lead.dRel - (speed + STOP_DISTANCE)
    opening = min(lead.vRel, lead.vLead - speed)
    weight = min(weight, clip(surplus / 2., 0., 1.), interp(opening, [.4, 1.2, 3., 4.], [0., 1., 1., 0.]))
  return weight


def gap_recovery_weight(leads, speed, model_accel):
  """Advance a positive plan while an established lead is well beyond the stopping gap."""
  if not (12. < speed < 20. and model_accel > -.3):
    return 0.
  weight = min(interp(speed, [12., 14., 18., 20.], [0., 1., 1., 0.]),
               interp(model_accel, [-.3, -.1], [0., 1.]))
  for lead in leads:
    if (not lead.status or not traffic_radar_match(lead, leads[0], speed, min_accel=.05) or
        lead.radarTrackId != leads[0].radarTrackId):
      return 0.
    # Allow for the speed difference plus another second of closure.
    closing = max(0., -lead.vRel, speed - lead.vLead)
    room = lead.dRel - desired_follow_distance(speed, speed - closing, 1.) - closing
    weight = min(weight, interp(room, [3., 7.], [0., 1.]), interp(closing, [.3, .8], [1., 0.]),
                 interp(lead.aLeadK, [.05, .25], [0., 1.]))
  return weight


def rolling_surplus(leads, speed, follow, planned, measured, model_accel):
  """Return excess range for pickup and a coast weight for an easing slowdown."""
  if not (leads[0].status and 7. <= speed < 35. and follow == 1.
          and all(math.isfinite(v) for v in (planned, measured, model_accel))):
    return 0., 0.
  pickup = 4. if speed >= 12. and -.1 <= model_accel and 0. <= planned < .5 and -.15 <= measured < .6 else 0.
  easing = 1. if speed < 18. and planned < -.6 and measured < -.6 and model_accel > planned + .4 else 0.
  for lead in leads:
    if not lead.status:
      continue
    if (freeway_radar_track(lead) is None or not math.isfinite(lead.vRel) or
        abs(lead.vLead-speed-lead.vRel) > .30):
      return 0., 0.
    motion = min(lead.vRel, lead.vLead-speed)
    closing = max(0., -motion)
    # Subtract the complete profile and stopping differential before
    # counting any surplus. Never anticipate a lead acceleration.
    room = lead.dRel - desired_follow_distance(speed, speed-closing, follow) - closing
    pickup = min(pickup, max(0., room) * interp(motion, [-.4, 0., .8, 1.5], [0., 1., 1., 0.])
                 * interp(lead.aLeadK, [-.2, 0., .6, 1.], [0., 1., 1., 0.]))
    easing = min(easing, interp(room, [0., 2.], [0., 1.]) * interp(motion, [-.5, 0.], [0., 1.])
                 * interp(lead.aLeadK, [-1., -.5], [0., 1.]))
  return pickup, easing


EXIT_COAST_WEIGHT = .6


class LeadExit(NamedTuple):
  radar_frame: int
  radar_gap: float
  initial_model_accel: float
  frame: int
  model_accel: float
  clear_since: int = 0


def lead_exit_coast(previous, leads, speed, frame, model_accel):
  """Confirm a near radar lead was replaced by a substantially farther pair of vision estimates."""
  primary, secondary = leads
  if not all(lead.status and abs(lead.yRel) <= 1. and 3. <= lead.vLead <= 25.
             and -1.5 <= lead.aLeadK <= 1.5 and abs(lead.vRel - (lead.vLead - speed)) <= .75
             for lead in leads):
    return None, 0.
  if (freeway_radar_track(primary) is not None and secondary.radar and secondary.radarTrackId == primary.radarTrackId
      and .70 <= secondary.modelProb <= 1. and abs(primary.dRel - secondary.dRel) < .5
      and speed < primary.dRel < speed + STOP_DISTANCE + 4. and abs(primary.vRel) < 1.):
    return LeadExit(frame, primary.dRel, model_accel, frame, model_accel), 0.

  if (previous is None or not 0 < frame - previous.frame <= 100_000_000 or frame - previous.radar_frame > 2_000_000_000
      or not (.90 <= primary.modelProb <= 1. and .70 <= secondary.modelProb <= 1.)
      or not (abs(primary.dRel - secondary.dRel) <= 4. and abs(primary.vLead - secondary.vLead) <= 1.5)
      or any(lead.radar or lead.radarTrackId != -1 for lead in leads)):
    return None, 0.

  # Radar loss alone gives no relief. Require both estimates beyond the
  # stationary stopping distance and a model already easing its brake request.
  gap = min(primary.dRel, secondary.dRel)
  if gap < previous.radar_gap + 4. or model_accel < previous.model_accel - .05:
    return None, 0.
  clear = (model_accel >= previous.initial_model_accel + .2 and gap >= desired_follow_distance(speed, 0., 1.) + 2.
           and model_accel >= previous.model_accel and all(lead.aLeadK > -.5 for lead in leads))
  since = (previous.clear_since or frame) if clear else 0
  state = previous._replace(frame=frame, model_accel=model_accel, clear_since=since)
  return state, EXIT_COAST_WEIGHT if since and frame - since >= 150_000_000 else 0.


class ExitBraking(NamedTuple):
  start: int
  frame: int
  reference: np.ndarray
  remaining: np.ndarray

  def restore(self, history, leads, speed, frame):
    """Restore at most the braking history we released, only if a slower lead returns."""
    for lead in leads:
      if (lead.status and .9 <= lead.modelProb <= 1. and abs(lead.yRel) <= 1. and 0. <= lead.vLead < speed
          and 0. < lead.dRel <= desired_follow_distance(speed, lead.vLead, 1.) + 2.):
        # Bound the reversal of the cost at the same rate as the release.
        # The solver can still brake harder for either measured obstacle.
        undo = np.minimum(self.remaining, np.clip(history - self.reference, 0., EXIT_COAST_WEIGHT * .10))
        return history - undo, self._replace(frame=frame, remaining=self.remaining - undo)
    return history, self._replace(frame=frame)


def opening_coast_weight(leads, speed, planned, measured, model_accel):
  """Release mild residual braking on a verified pullaway. No positive boost."""
  if not (10. < speed < 18. and -.30 <= planned < 0. and -.5 < measured < -.2 and .05 < model_accel < 1.5):
    return 0.
  weight = min(interp(speed, [10., 11., 17., 18.], [0., 1., 1., 0.]), interp(model_accel, [.05, .25], [0., 1.]))
  for lead in leads:
    if (freeway_radar_track(lead) is None or lead.radarTrackId != leads[0].radarTrackId
        or not traffic_radar_match(lead, leads[0], speed) or not 0. < lead.aLeadK < 1.5):
      return 0.
    motion = min(lead.vRel, lead.vLead - speed)
    # Allow at most two seconds of measured opening, capped at one
    # metre. Never credit a forecast acceleration or reduce headway.
    room = lead.dRel - speed - STOP_DISTANCE + min(1., 2. * motion)
    weight = min(weight, interp(motion, [.2, .5, 2., 3.], [0., 1., 1., 0.]),
                 interp(lead.aLeadK, [0., .15], [0., 1.]), clip(room / .5, 0., 1.))
  return weight


def rolling_opening_weight(leads, speed, follow, cruise):
  """Scale the pickup gain by StarPilot's tracked-lead bias, after rolling_surplus validates the returns."""
  if not 12. <= speed < 22. or not leads[0].status:
    return 0.
  # Use the full buffer, with no credit for future lead acceleration.
  reference = speed * follow + STOP_DISTANCE
  weight = 1.
  for lead in leads:
    if not lead.status:
      continue
    if not (lead.vRel > .2 and lead.vLead > speed + .2 and lead.aLeadK >= .05):
      return 0.
    # Fade in with spare headway and back out before a distant lead.
    # One metre of bias gives full weight. Never shift the measured lead.
    bias = get_tracked_lead_catchup_bias(speed, lead.dRel, reference, 0., v_cruise=cruise, y_rel=lead.yRel,
                                         speed_range=(12., 14.), min_headway_margin=.06, full_headway_margin=.09,
                                         fade_margins=(.6, 1.), bias_gain=1., bias_cap=1.)
    weight = min(weight, bias)
  return weight


def traffic_surplus_weight(leads, speed, planned, measured, model_accel):
  """Scale pickup only when both radar slots confirm a large moving surplus."""
  if not (7. < speed < 13. and 0. < planned < 1. and 0. < measured < 1. and 0. <= model_accel < 1.):
    return 0.
  weight = interp(speed, [7., 8., 12., 13.], [0., 1., 1., 0.])
  for lead in leads:
    if (freeway_radar_track(lead) is None or lead.radarTrackId != leads[0].radarTrackId
        or not traffic_radar_match(lead, leads[0], speed, min_accel=.05) or lead.aLeadK >= 1.):
      return 0.
    motion = min(lead.vRel, lead.vLead - speed)
    closing = max(0., -motion)
    # Reserve the full buffer, stopping differential and another second of closing.
    spare = lead.dRel - desired_follow_distance(speed, speed - closing, 1.) - closing
    # Keep the boost proportional to measured motion. At matched
    # speed, support only the acceleration the lead is already making.
    headroom = lead.aLeadK + max(motion, 0.) * .5 - max(planned, measured)
    # Fade out above twice the selected headway. At ordinary spacing
    # the moving profile and its braking response are left alone.
    weight = min(weight, interp(lead.dRel / speed, [2.1, 2.5], [0., 1.]),
                 interp(headroom, [0., .25], [0., 1.]), interp(spare, [3., 5., 10., 13.], [0., 1., 1., 0.]),
                 interp(motion, [-.2, 0., 1.5, 2.], [0., 1., 1., 0.]))
  return weight


def rolling_pullaway(leads, speed, planned, measured, model_accel, *, traffic=False):
  """Match a verified opening lead while the current plan is still accelerating."""
  if not (0. < planned < .50 and 0. <= measured < .55 and leads[0].status):
    return 0.
  if traffic:
    # In full Traffic Mode, keep all six metres of the standstill buffer.
    # Only move the existing positive plan forward on a measured pullaway.
    weight = interp(speed, [5., 7., 11., 13.], [0., 1., 1., 0.])
    if not (measured > 0. and -.50 < model_accel <= 0. and weight > 0.):
      return 0.
    weight *= interp(model_accel, [-.50, -.30], [0., 1.])
  elif not (18. <= speed < 22. and model_accel >= 0.):
    return 0.
  else:
    weight = interp(speed, [18., 18.5, 21., 22.], [0., 1., 1., 0.])
  for lead in leads:
    if not lead.status:
      continue
    if (freeway_radar_track(lead) is None or lead.radarTrackId != leads[0].radarTrackId or not .05 <= lead.aLeadK < .60 or
        not abs(lead.vLead - speed - lead.vRel) <= .30):
      return 0.
    motion = min(lead.vRel, lead.vLead - speed)
    # Retain the full standstill buffer. Fade before matching speed or
    # reaching the normal moving target, whichever comes first.
    room = lead.dRel - (speed + STOP_DISTANCE)
    distance = interp(room, [1., 2., 4., 6.] if traffic else [.20, .65, 2., 3.], [0., 1., 1., 0.])
    weight = min(weight, distance, interp(motion, [.20, .50, .80, 1.5], [0., 1., 1., 0.]))
  return weight


def freeway_closing_reference(leads, speed):
  """Keep a measured surplus closing toward the rolling reference."""
  if not 22. < speed < 35. or not leads[0].status:
    return 0.
  offset = math.inf
  for lead in leads:
    if not lead.status:
      continue
    if (freeway_radar_track(lead) is None or not -.15 < lead.aLeadK < .4 or
        not abs(lead.vLead - speed - lead.vRel) <= .3):
      return 0.
    closing = max(speed - lead.vLead, -lead.vRel)
    if not 0. < closing < 2.5:
      return 0.
    # Reserve four seconds of observed closure above the matched-speed
    # reference. No credit for projected lead acceleration.
    spare = lead.dRel - (speed + TRAFFIC_MOVING_BUFFER) - 4. * closing
    if spare <= 0.:
      return 0.
    differential = desired_follow_distance(speed, speed - closing, 1.) - (speed + STOP_DISTANCE)
    weight = interp(closing, [0., .2, 1.5, 2.5], [0., 1., 1., 0.])
    weight *= interp(lead.aLeadK, [-.15, 0., .2, .4], [0., 1., 1., 0.])
    # Keep part of the relative stopping distance in the cost even on a
    # steady approach. Once speeds match, the existing rolling cost wins.
    reduction = min(spare, MAX_MOVING_COMFORT_REDUCTION + min(4., .65 * differential))
    offset = min(offset, weight * reduction)
  return offset * interp(speed, [22., 25., 34., 35.], [0., 1., 1., 0.])


def freeway_gap_adjustments(leads, speed):
  """Return the comfort allowance and room for an existing positive plan, in metres."""
  if not 22. < speed < 35. or not leads[0].status:
    return 0., 0.
  # The normal moving reference leaves four metres beyond one second
  # of travel. Fade out the extra allowance over the last 0.75 m of it.
  reference = speed + STOP_DISTANCE - MAX_MOVING_COMFORT_REDUCTION
  weight = interp(speed, [22., 25., 34., 35.], [0., 1., 1., 0.])
  allowance = MAX_MOVING_COMFORT_REDUCTION * weight
  surplus = 4.
  for lead in leads:
    if not lead.status:
      continue
    if not (freeway_radar_track(lead) is not None and math.isfinite(lead.vRel)
            and abs(lead.vRel - (lead.vLead - speed)) <= .3):
      return 0., 0.
    # Both radar slots must have room after accounting for closure.
    # Do not count a projected lead acceleration as available distance.
    motion = min(lead.vRel, lead.vLead - speed)
    room = lead.dRel - reference - 4. * max(0., -motion)
    steady = interp(motion, [-.4, -.1, .8, 1.5], [0., 1., 1., 0.])
    steady *= interp(lead.aLeadK, [-.30, -.10, .20, .50], [0., 1., 1., 0.])
    allowance = min(allowance, steady * interp(room, [-.75, 1.25], [0., MAX_MOVING_COMFORT_REDUCTION]))
    # The earlier positive-plan response needs tighter agreement on
    # motion, a non-slowing lead and a further 25 cm of clearance.
    if (0. <= lead.aLeadK <= .3 and abs(lead.vRel) <= .4 and abs(lead.vLead - speed) <= .4
        and abs(lead.vRel - (lead.vLead - speed)) <= .2):
      surplus = min(surplus, room)
    else:
      surplus = 0.
  return allowance, max(0., surplus - .25) * weight


def traffic_lead_response(leads, speed, follow, accel, model_accel):
  """Return a comfort offset in metres and an opening weight for one radar observation."""
  # The Camry can report the same car twice, one slot without a vision
  # match. Require agreement and use the more restrictive of the two.
  if not all(math.isfinite(value) for value in (speed, follow, accel, model_accel)):
    return 0., 0.
  if not leads[0].status or not any(lead.status and .95 <= lead.modelProb <= 1. for lead in leads):
    return 0., 0.
  margin = STOP_DISTANCE + speed * follow
  comfort, opening = max(1., STOP_DISTANCE - TRAFFIC_MOVING_BUFFER), 1.
  for lead in leads:
    if not lead.status:
      continue
    if not (lead.radar and lead.radarTrackId >= 0 and 0. <= lead.modelProb <= 1. and
            abs(lead.yRel) <= 1. and 0. < lead.dRel < 50. and -.1 <= lead.vLead < 20. and
            -.9 < lead.aLeadK < 3. and abs(lead.vRel - (lead.vLead - speed)) <= .35 and
            abs(lead.dRel - leads[0].dRel) <= .35 and abs(lead.yRel - leads[0].yRel) <= .25 and
            abs(lead.vLead - leads[0].vLead) <= .4 and abs(lead.aLeadK - leads[0].aLeadK) <= .4):
      return 0., 0.
    delta = min(lead.vRel, lead.vLead - speed)
    room = lead.dRel - margin
    # Use the existing stopping-distance term plus half a second of
    # closure. Taper out near the reference and during lead braking.
    closing = max(0., -delta)
    reserve = room - .5 * closing - max(0., desired_follow_distance(speed, max(lead.vLead, 0.), follow) - margin)
    if speed < 2.5 and -.95 < model_accel <= 0. and -1.3 < accel <= 0. and lead.vLead < 1.5:
      weight = interp(speed, [.25, .7, 1.8, 2.5], [0., 1., 1., 0.])
      weight *= interp(closing, [.6, 1.25], [1., 0.]) * interp(lead.aLeadK, [-.9, -.25], [0., 1.])
    elif model_accel >= 0. and accel >= -.1 and lead.modelProb >= .95 and lead.aLeadK >= 0.:
      weight = interp(speed, [3., 5., 10., 12.], [0., 1., 1., 0.])
      weight *= interp(closing, [0., .25], [1., 0.])
      # The automatic traffic profile can stay fully engaged at 30 mph.
      # Above the old taper, only recover surplus beyond the full buffer
      # and a second of travel when the lead is pulling away. Deduct the
      # moving discount already included in the solver.
      if speed > 10. and follow == 1. and delta > 0. and accel >= 0.:
        surplus = clip(room - .25, 0., 1.)
        moving = MAX_MOVING_COMFORT_REDUCTION * interp(speed, [12., 20.], [0., 1.])
        opening_gap = max(0., surplus - moving) * interp(delta, [0., .25], [0., 1.])
        weight = max(weight, opening_gap * interp(speed, [13., 14.], [1., 0.]))
    else:
      weight = 0.
    offset = weight * clip(reserve + 1., 0., 1.)
    # Both offsets reach zero at 4 m/s. Keep the moving buffer through
    # this transition as speeds equalize. Subtract the stopping distance
    # difference and taper to zero at 0.2 m/s of closure.
    if (2.5 < speed < 5.5 and .5 <= follow < 1. and lead.modelProb >= .95 and closing < .20
        and 0. <= lead.aLeadK <= .5 and -.45 < accel < .5 and model_accel > -.30):
      reduction = STOP_DISTANCE - TRAFFIC_MOVING_BUFFER
      matched = interp(speed, [2.5, 3.5, 4.5, 5.5], [0., 1., 1., 0.])
      matched *= interp(closing, [.04, .20], [1., 0.])
      matched *= interp(model_accel, [-.30, -.10], [0., 1.]) * interp(accel, [-.45, -.25], [0., 1.])
      offset = max(offset, reduction * matched * clip((reserve + reduction) / .4, 0., 1.))
    comfort = min(comfort, offset)
    # A radar-only duplicate can accompany a vision match during roll-out.
    # Only count it for the rising history of an already accelerating car.
    # The Sport ceiling and gap reduction still require both vision matches.
    duplicate = (lead.modelProb == 0. and .25 < speed < 4. and accel > .25 and model_accel > .25
                 and delta > 1. and lead.aLeadK > .25 and lead.dRel > STOP_DISTANCE + speed + 2.)
    if lead.aLeadK < 0. or (lead.modelProb < .95 and not duplicate) or model_accel < 0. or accel < -.1:
      opening = 0.
    else:
      opening = min(opening, clip(room / 1.5, 0., 1.) * interp(delta, [.25, 1., 3., 4.], [0., 1., 1., 0.]))
  return comfort, opening * interp(speed, [13., 14.], [1., 0.])


def traffic_radar_match(lead, primary, speed, *, min_accel=-3., max_speed=20.):
  return (lead.radar and lead.radarTrackId >= 0 and .95 <= lead.modelProb <= 1. and abs(lead.yRel) <= 1.
          and 2.5 <= lead.vLead < max_speed and 0. < lead.dRel < 50. and min_accel < lead.aLeadK < 3.
          and abs(lead.vRel - (lead.vLead-speed)) <= .35 and abs(lead.dRel-primary.dRel) <= .35
          and abs(lead.yRel-primary.yRel) <= .25 and abs(lead.vLead-primary.vLead) <= .4
          and abs(lead.aLeadK-primary.aLeadK) <= .4)


def traffic_reversal_preview(leads, speed, follow, model_accel):
  """Anticipate closure when the lead brakes hard while the gap is still opening."""
  rolling = 18. <= speed < 22. and follow == 1.
  if not ((4. <= speed < 18. or rolling) and .75 <= follow <= 1. and -6. < model_accel <= 0. and leads[0].status):
    return 0.
  preview = 2.4
  for lead in leads:
    if not lead.status:
      continue
    if not traffic_radar_match(lead, leads[0], speed, min_accel=-6., max_speed=23. if rolling else 20.) or lead.aLeadK >= -1.5:
      return 0.
    if rolling and (lead.aLeadK >= -3. or lead.radarTrackId != leads[0].radarTrackId):
      return 0.
    room = lead.dRel - (STOP_DISTANCE + speed * follow)
    opening = max(lead.vRel, lead.vLead - speed)
    projected_closing = -.5 * lead.aLeadK - opening
    weight = interp(projected_closing, [0., .75], [0., 1.]) * interp(room, [1., 3.], [1., 0.])
    weight *= interp(-lead.aLeadK, [1.5, 3.], [0., 1.])
    # The model can lag radar. A neutral prediction requires a stronger
    # measured deceleration before old acceleration is discounted.
    confirmed = max(-model_accel, 2.4 * interp(-lead.aLeadK, [2., 3.], [0., 1.]))
    if rolling:
      weight *= interp(-lead.aLeadK, [3., 3.5], [0., 1.])
    preview = min(preview, weight * -lead.aLeadK, confirmed)
  return preview


def crawl_departure_weight(leads, speed, follow, accel, model_accel, planned):
  """Ease residual braking below 3 m/s when a verified lead pulls away."""
  if not (.25 < speed < 3. and .5 <= follow <= 1. and -1.2 < accel < 0. and -.6 < planned < 0.
          and .25 < model_accel < 2. and leads[0].status):
    return 0.
  # The low-speed override can place a duplicate without a vision score
  # first. Require a high-confidence association and check every return.
  primary, tracks = TrafficLeadDeparture.departing_lead(leads, speed)
  if primary is None:
    return 0.
  opening = 1.
  for lead in leads:
    if not lead.status:
      continue
    if not (lead.radar and lead.radarTrackId in tracks and abs(lead.yRel) <= .75
            and STOP_DISTANCE + speed*follow < lead.dRel <= 10. and 0. < lead.aLeadK < 2.
            and .5 < lead.vRel < 3. and abs(lead.vLead-speed-lead.vRel) <= .2):
      return 0.
    opening = min(opening, lead.vRel, lead.vLead-speed)
  return opening


def crawl_coast_weight(leads, speed, follow, accel, model_accel, planned):
  """Ease residual braking only when the slowing car ahead is accelerating again."""
  if not (3. <= speed < 7. and .5 <= follow <= 1. and -1.2 < accel < 0. and
          -1.2 < planned < -.1 and -.95 < model_accel <= .25 and leads[0].status):
    return 0.
  weight = interp(model_accel, [-.95, -.45], [0., 1.])
  for lead in leads:
    if not lead.status:
      continue
    if not traffic_radar_match(lead, leads[0], speed) or not .45 < lead.aLeadK < 2.:
      return 0.
    # Do not credit projected acceleration or a smaller standstill buffer.
    # Retain an extra second of closure beyond the full following reference.
    relative = min(lead.vRel, lead.vLead-speed)
    if not -1. < relative < 2.:
      return 0.
    closing = max(0., -relative)
    spare = lead.dRel - desired_follow_distance(speed, speed-closing, follow) - closing
    weight = min(weight, interp(spare, [2., 4.], [0., 1.]), interp(relative, [-1., -.3], [0., 1.]),
                 interp(lead.aLeadK, [.45, .90], [0., 1.]))
  return weight


def traffic_pull_away_weight(leads, speed, follow, accel, model_accel):
  """Weight for releasing a mild braking plan behind a confirmed accelerating lead."""
  if not (4. <= speed < 14. and .75 <= follow <= 1. and -.5 < accel < .5 and
          .05 < model_accel < 3. and leads[0].status):
    return 0.
  weight = interp(model_accel, [.05, .30], [0., 1.])
  for lead in leads:
    if not lead.status:
      continue
    if not traffic_radar_match(lead, leads[0], speed) or not .1 < lead.aLeadK < 2.:
      return 0.
    opening = min(lead.vRel, lead.vLead - speed)
    if not .4 < opening < 3.:
      return 0.
    # A faster lead can clear the relative stopping-distance reference
    # before it clears the equal-speed reference. Bound the credit.
    reference = max(speed * follow + .5 * STOP_DISTANCE, desired_follow_distance(speed, speed + opening, follow))
    weight = min(weight, interp(lead.dRel - reference, [0., .4], [0., 1.]),
                 interp(lead.aLeadK, [.1, .35], [0., 1.]), interp(opening, [.4, .8], [0., 1.]))
  return weight * interp(speed, [4., 5., 13., 14.], [0., 1., 1., 0.])


def traffic_history_weights(leads, speed, follow, accel, model_accel, *, planned=0., cruise=None):
  """Return the moving allowance in metres, approach deceleration and release weight."""
  if not (4. <= speed < 14. and .5 <= follow <= 1. and leads[0].status and math.isfinite(accel) and math.isfinite(model_accel)):
    return 0., 0., 0.
  reduction = max(0., STOP_DISTANCE - TRAFFIC_MOVING_BUFFER)
  allowance = reduction
  # A short, shrinking gap can keep losing range after braking starts.
  # In that case allow a paired cue above the ordinary traffic preview.
  closing_limit = 0.
  if follow == 1. and planned < -.4 and accel < -.2 and model_accel < -1. and 7. < speed < 14.:
    closing_limit = min(1.9, -planned + .25)
  braking, release = max(TRAFFIC_LEAD_MAX_DECEL, closing_limit), 1.
  easing = 0.
  surplus = reduction
  if -1.5 <= planned < -.25 and -1.8 < accel < -.25 and model_accel > -.55:
    # Both the prior plan and the car must be braking harder than the model.
    excess = min(0., model_accel) - max(accel, planned)
    easing = interp(excess, [.15, .50], [0., 1.]) * interp(model_accel, [-.55, -.30], [0., 1.])
  for lead in leads:
    if not lead.status:
      continue
    if not traffic_radar_match(lead, leads[0], speed):
      return 0., 0., 0.
    room = lead.dRel - (STOP_DISTANCE + speed * follow)
    delta = min(lead.vRel, lead.vLead - speed)
    # Scale the benefit of following a tracked car by the excess time
    # gap, as in StarPilot, using the Camry traffic speed range. Keep
    # the full stopping differential and half a second of closure.
    closing_speed = max(0., -delta)
    reference = desired_follow_distance(speed, speed-closing_speed, follow) + .5 * closing_speed
    spare = get_tracked_lead_catchup_bias(speed, lead.dRel, reference, closing_speed,
                                         v_cruise=cruise, y_rel=lead.yRel, speed_range=(4., 6.),
                                         min_headway_margin=.10, full_headway_margin=.35)
    surplus = min(surplus, spare)
    # Above crawl speed, blend toward the same moving buffer on a
    # sustained radar match. Account for the road-speed discount below.
    if model_accel < 0. or accel < -.1 or lead.aLeadK < 0.:
      allowance = 0.
    else:
      # Respect the extra stopping distance even for a small closing
      # speed. At higher speeds the same relative motion costs more room.
      extra = desired_follow_distance(speed, speed + delta, follow) - (STOP_DISTANCE + speed * follow)
      # Hold the moving allowance through small relative speed changes.
      # It still vanishes at 0.5 m of extra stopping distance.
      matched = interp(extra, [.2, .5], [1., 0.]) * interp(delta, [.35, .75], [1., 0.])
      # Follow an accelerating lead only out of surplus beyond the full
      # buffer. Taper that allowance as the relative speed drops to zero.
      opening = clip(room - 1., 0., 1.) * interp(delta, [0., .5, 2., 3.], [0., 1., 1., 0.])
      # Deduct projected closure before tapering the moving allowance.
      # A range-only taper can repeatedly overshoot at matched speed.
      reserve = lead.dRel - reference + reduction
      steady = matched * clip(reserve / .4, 0., 1.) * interp(accel, [.5, 1.], [1., 0.])
      # Avoid chasing a short burst of acceleration by the lead.
      settled = interp(lead.aLeadK, [.5, 1.], [1., 0.])
      allowance = min(allowance, reduction * max(steady, opening) * settled)
    # When already closing, the lead's acceleration alone understates
    # the slowdown. Ease off earlier only where the model agrees.
    closing = -max(lead.vRel, lead.vLead - speed)
    approach = (interp(closing, [.5, 1.25], [0., 1.]) * interp(room, [0., 2.], [1., 0.])
                * interp(lead.aLeadK, [-.35, -.1], [1., 0.]))
    cue = approach * min(TRAFFIC_LEAD_MAX_DECEL, max(0., -model_accel), max(0., .35*closing-lead.aLeadK))
    if closing_limit and lead.dRel < speed * follow + TRAFFIC_MOVING_BUFFER and lead.aLeadK < -.25 and closing > .7:
      weight = interp(-room, [2., 4.], [0., 1.]) * interp(closing, [.7, 1.2], [0., 1.])
      weight *= interp(-lead.aLeadK, [.25, .5], [0., 1.])
      cue = max(cue, weight * min(closing_limit, -model_accel, closing - lead.aLeadK))
    braking = min(braking, cue)
    # The lead can finish slowing before the old braking plan catches up.
    # Fade if even mild closure is projected over the next second.
    projected = delta + min(0., lead.aLeadK)
    easing = min(easing, interp(projected, [-.30, .30], [0., 1.]) * interp(delta, [0., .10], [0., 1.])
                 * interp(lead.aLeadK, [-.35, -.10], [0., 1.]))
    # Keep the existing stronger pull-away check for a positive model request.
    if model_accel <= 0. or accel > -.1 or lead.aLeadK < -.7:
      release = 0.
    else:
      release = min(release, interp(projected, [1., 2.], [0., 1.]) * clip(room-2., 0., 1.))
  taper = interp(speed, [4., 5., 10.5, 12.], [0., 1., 1., 0.])
  if speed > 10.5 and model_accel > 0. and accel >= 0. and follow == 1.:
    # Fill the dip between the traffic and road-speed allowances only
    # for surplus distance. Subtract the road allowance before blending.
    moving = MAX_MOVING_COMFORT_REDUCTION * interp(speed, [12., 20.], [0., 1.])
    support = min(1., surplus) * clip(model_accel / .2, 0., 1.)
    taper = max(taper, support * interp(speed, [13., 14.], [1., 0.]))
    allowance = max(0., allowance - moving)
  # The planner applies 20% of this weight to the previous braking
  # trajectory. Limit this earlier release to 6% per update, preserving
  # the existing response when the lead is already pulling away.
  return allowance * taper, braking, max(release, min(.30, easing * min(1., surplus)))


class StandstillRelease:
  """Debounce a switch from a model stop to free cruise while stationary."""
  def __init__(self):
    self.held = False
    self.previous = 0
    self.clear_since = None
    self.clear_frames = 0

  def update(self, *, active, valid, stamp, model_stop, should_stop, cruise):
    if not active:
      self.__init__()
      return False
    if not valid or stamp <= 0:
      self.previous = 0
      self.clear_since = None
      return self.held
    if stamp <= self.previous:
      self.clear_since = None
      return self.held
    if stamp - self.previous > 100_000_000:
      self.clear_since = None
    self.previous = stamp
    if should_stop:
      self.held |= model_stop
      self.clear_since = None
      return False
    if not self.held:
      return False
    if not cruise:
      self.clear_since = None
      return True
    # Require three distinct 20 Hz plans spanning at least 100 ms.
    if self.clear_since is None:
      self.clear_since = stamp
      self.clear_frames = 0
    self.clear_frames += 1
    if self.clear_frames < 3 or stamp - self.clear_since < 100_000_000:
      return True
    self.held = False
    self.clear_since = None
    return False


class LongitudinalPlanner:
  def __init__(self, CP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    self.fcw = False
    self.dt = dt
    self.allow_throttle = True
    self.traffic_coast_preview = False
    self.throttle_permission = ThrottlePermission()
    self.gas_coast_stamp = None
    self.traffic_lead_departure = TrafficLeadDeparture()
    self.stop_release = StandstillRelease()
    self.departure_reference = None
    self.approach_headway = None
    self.rolling_radar = None
    self.freeway_radar = None
    self.surplus_radar = None
    self.gap_sample = None
    self.slow_sample = None
    self.opening_coast = None
    self.lead_exit = None
    self.exit_braking = None
    self.traffic_radar = None
    self.traffic_preview = (0., 0.)
    self.traffic_recovery = 0.
    self.crawl_coast = 0.
    self.planned_cruise_speed = 0.0

    self.coordinator = LongitudinalCoordinator()
    self.coordinated_output = None
    self.coordinated_valid = True
    self.a_desired = init_a
    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.v_model_error = 0.0

    self.lead_one = Lead()
    self.lead_two = Lead()

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)
    self.solverExecutionTime = 0.0

  def _slow_approach(self, sm, speed, stamp, crawl):
    """Shape the MPC reference on a confirmed slowdown or final approach."""
    previous, self.slow_sample = self.slow_sample, None
    leads = self.lead_one, self.lead_two
    model = sm['modelV2'].action
    now = time.monotonic_ns()
    frame = sm['radarState'].mdMonoTime
    if not (0 < frame <= now and now - frame <= 150_000_000 and
            all(lead.status and lead.radar and lead.radarTrackId >= 0 for lead in leads)):
      return 0.

    distance = min(lead.dRel for lead in leads)
    if crawl:
      # The low-speed radar override can put an unscored duplicate first.
      # Require a vision match and agreement on both ranges and velocities.
      # A fixed range alone admits distant obstacles at a crawl. Only
      # consider the last six seconds of travel at the current speed.
      approach_range = min(24., TRAFFIC_MOVING_BUFFER + 6.*speed)
      if not (-1.5 < self.a_desired < -.05 and -1.5 < sm['carState'].aEgo < -.05 and
              -1.6 < model.desiredAcceleration <= 0. and max(lead.modelProb for lead in leads) >= .95 and
              all(0. <= lead.modelProb <= 1. and abs(lead.yRel) <= .75 and abs(lead.yRel-leads[0].yRel) <= .35 and
                  distance <= lead.dRel < approach_range and lead.dRel-distance <= .5 and abs(lead.vLead-leads[0].vLead) <= .4 and
                  -.3 < lead.vLead < .8 and -2. < lead.aLeadK <= .1 and max(lead.vRel, lead.vLead-speed) < .1 and
                  abs(lead.vLead-speed-lead.vRel) <= .35 for lead in leads)):
        return 0.
      # Treat the lead as stationary. Reserve 0.8 s of travel and the
      # distance to brake at 1.25 m/s² before allowing any relief.
      room = distance - TRAFFIC_MOVING_BUFFER
      spare = room - .8*speed - speed**2/2.5
      if spare <= 0. or speed**2 >= -2.*sm['carState'].aEgo*room:
        return 0.
    else:
      if not (-.95 < self.a_desired < 0. and -1.5 < model.desiredAcceleration < -.4 and
              abs(model.desiredCurvature)*speed**2 < .35 and
              all(0 < sm.logMonoTime.get(k, 0) <= now and now-sm.logMonoTime[k] <= 100_000_000
                  for k in planner_required_services(False, False)) and
              all(traffic_radar_match(lead, leads[0], speed) and lead.dRel < speed+5. and
                  -1.4 < lead.aLeadK < -.3 and -1.8 < max(lead.vRel, lead.vLead-speed) < -.2 for lead in leads)):
        return 0.

    tracks = frozenset(lead.radarTrackId for lead in leads)
    self.slow_sample = stamp, frame, tracks, distance, crawl
    if previous is None or not (0 < stamp-previous[0] <= 100_000_000 and 0 < frame-previous[1] <= 100_000_000 and
                                tracks & previous[2] and abs(distance-previous[3]) < .5 and crawl == previous[4]):
      return 0.

    history = self.mpc.prev_a
    if crawl:
      # Use constant deceleration to the 4 m buffer throughout the approach.
      # The delay reserve above is an eligibility check, not a second offset
      # to stop short of. Fade out the relief below 0.7 m/s and never bias
      # the reference toward near-zero braking to keep crawling.
      weight = interp(spare, [0., .8], [0., 1.]) * interp(speed, [.4, .7, 4., 6.], [0., 1., 1., 0.])
      target = min(-.15, -speed**2 / (2.*room))
      window = (T_IDXS_MPC > 0.) & (T_IDXS_MPC < 1.)
      self.mpc.prev_a = history + weight * np.where(window, np.clip(target-history, 0., .045), 0.)
      return weight * (STOP_DISTANCE - TRAFFIC_MOVING_BUFFER)

    # Start a mild slowdown earlier, before closure builds into a sharp
    # correction. Leave every stronger braking reference alone.
    target = max(-TRAFFIC_LEAD_MAX_DECEL, model.desiredAcceleration, *(lead.aLeadK + .35*lead.vRel for lead in leads))
    window = (T_IDXS_MPC > 0.) & (T_IDXS_MPC < 1.5)
    step = clip(self.a_desired - target, 0., .055)
    self.mpc.prev_a = history - np.where(window, np.clip(history-target, 0., step), 0.)
    return 0.

  def _rolling_brake(self, sm, speed, stamp):
    """Confirm the approach across the Traffic Mode transition using fresh radar updates."""
    previous = self.rolling_radar
    self.rolling_radar = None
    cs, controls, fc, model = (sm[k] for k in ('carState', 'controlsState', 'frogpilotCarState', 'modelV2'))
    if not (controls.enabled and controls.longControlState == LongCtrlState.pid and not cs.steeringPressed
            and model.meta.turnDirection == 'none' and abs(model.action.desiredCurvature) * speed**2 < .5
            and not fc.forceCoast and not sm['radarState'].radarErrors and sm.all_checks(['frogpilotCarState', 'liveParameters'])):
      return 0.
    now = time.monotonic_ns()
    if not all(0 < sm.logMonoTime.get(k, 0) <= now and now - sm.logMonoTime[k] <= 100_000_000
               for k in planner_required_services(False, False)):
      return 0.
    leads = self.lead_one, self.lead_two
    tracks = tuple(lead.radarTrackId for lead in leads if lead.status)
    fp = sm['frogpilotPlan']
    brake = rolling_brake_preview(leads, speed, fp.tFollow, model.action.desiredAcceleration, self.a_desired)
    reversal = 0.
    # At 18–22 m/s the freeway history is inactive. Include a close,
    # rapidly slowing track even if the model has only reached coast.
    # The reversal check still requires a second fresh speed measurement.
    if ((18. <= speed < 22. and not fc.trafficMode and fp.trafficModeBlend == 0. and self.lead_one.aLeadK < -3.) or
        (fc.trafficMode and fp.trafficModeBlend == 1.) or
        (model.action.desiredAcceleration < -2.5 and self.lead_one.aLeadK < -3.)):
      reversal = traffic_reversal_preview(leads, speed, fp.tFollow, model.action.desiredAcceleration)
    # A lead can brake during gap recovery before the current closing
    # speed consumes the stopping margin. With a neutral model, require
    # both slots to report closure and a rapid measured drop in lead speed.
    model_braking = model.action.desiredAcceleration < -2.5
    hard_braking = (12. < speed < 20. and fp.tFollow == 1. and not fc.trafficMode and fp.trafficModeBlend == 0.
                    and -6. < model.action.desiredAcceleration <= 0. and all(
                      lead.status and lead.radarTrackId == leads[0].radarTrackId and
                      traffic_radar_match(lead, leads[0], speed, min_accel=-6.) and
                      lead.aLeadK < -3. and lead.dRel < speed * 2.2 and
                      (lead.vRel < .5 if model_braking else max(lead.vRel, lead.vLead - speed) < -.3) for lead in leads))
    # Keep the ordinary preview independent of the wider-range check.
    frame = sm['radarState'].mdMonoTime
    brake_frame = frame if hard_braking and 0 < frame <= now and now - frame <= 150_000_000 else 0
    self.rolling_radar = stamp, tracks, brake, reversal, self.lead_one.vLead, brake_frame
    if previous is None or not 0 < stamp - previous[0] <= 100_000_000 or previous[1] != tracks:
      return 0.
    # Bound only the additional history bias. The solver can still
    # brake harder, and an existing stronger trajectory stays intact.
    planned = max(0., -self.a_desired)
    preview = min(previous[2], brake, planned + .30)
    # Require a measured drop in speed as well as two braking estimates.
    elapsed = (stamp - previous[0]) * 1e-9
    slowing = (previous[4] - self.lead_one.vLead) / elapsed
    if (previous[5] and 0 < brake_frame - previous[5] <= 100_000_000 and
        slowing > (1. if model_braking else 2.5)):
      limit = interp(self.a_desired, [-.7, 0., .3], [1.15, .85, .45])
      preview = max(preview, min(2.4, planned + limit))
    if reversal > 0. and previous[3] > 0. and slowing > 1.:
      # Keep the original ramp while accelerating. Let a confirmed
      # slowdown carry more weight once braking is underway.
      limit = interp(self.a_desired, [-.85, .2], [1.15, .30])
      if speed >= 18. and slowing > 2.5:
        limit = 1.15
      preview = max(preview, min(previous[3], reversal, planned + limit))
    return preview

  def _coast_after_gas(self, sm, toggles, now):
    """Avoid resuming cruise acceleration into a short, decelerating model path."""
    # Each fresh model observation must renew the ceiling. Never resume it
    # across a gap, a cleared path or a control interruption.
    last = self.gas_coast_stamp
    self.gas_coast_stamp = None
    cs, controls, model = sm['carState'], sm['controlsState'], sm['modelV2']
    horizon = getattr(toggles, 'conditional_model_stop_time', 0)
    services = ['carState', 'controlsState', 'carControl', 'modelV2']
    if not (getattr(toggles, 'conditional_experimental_mode', False) and 0. < horizon < math.inf and
            controls.enabled and controls.personality == log.LongitudinalPersonality.aggressive and
            cs.canValid and cs.gearShifter == 'drive' and 5. <= cs.vEgo < 18. and not cs.brakePressed and
            model.action.longitudinalValid and -6. <= model.action.desiredAcceleration <= -.3 and
            len(model.position.x) == ModelConstants.IDX_N and 0. < model.position.x[-1] < cs.vEgo * min(horizon, 7.) and
            sm.all_checks(services) and all(0 < sm.logMonoTime.get(k, 0) <= now and
                                           now - sm.logMonoTime[k] <= 100_000_000 for k in services)):
      return False
    stamp = sm.logMonoTime['modelV2']
    if cs.gasPressed:
      self.gas_coast_stamp = stamp
    elif (last is not None and 0 < stamp - last <= 100_000_000 and
          sm['carControl'].longActive and controls.longControlState == LongCtrlState.pid):
      self.gas_coast_stamp = stamp
      return True
    return False

  def _traffic_response(self, sm, speed, cruise, now):
    self.traffic_recovery = 0.
    self.crawl_coast = 0.
    self.traffic_preview = (0., 0.)
    previous = self.traffic_radar
    self.traffic_radar = None
    cs, controls, fp, fc, model = (sm[k] for k in ('carState', 'controlsState', 'frogpilotPlan', 'frogpilotCarState', 'modelV2'))
    if not (fc.trafficMode and 0. < fp.trafficModeBlend <= 1. and .25 < speed < 14. and .5 <= fp.tFollow <= 5. and
            controls.personality == log.LongitudinalPersonality.aggressive and controls.enabled and
            controls.longControlState == LongCtrlState.pid and sm['carControl'].longActive and
            not (controls.forceDecel or fc.forceCoast or fp.forcingStop or fp.redLight or fp.stopSignConfirmed or fp.mapStopActive) and
            cs.canValid and cs.gearShifter == 'drive' and not cs.standstill and
            not (cs.gasPressed or cs.brakePressed or cs.parkingBrake or cs.brakeHoldActive or cs.leftBlinker or cs.rightBlinker or cs.steeringPressed) and
            model.meta.laneChangeState == 'off' and model.meta.turnDirection == 'none' and
            model.action.longitudinalValid and not model.action.shouldStop and abs(model.action.desiredCurvature) * speed**2 < .35 and
            speed + 1. < cruise <= 42. and fp.maxAcceleration > 0.):
      return 0., 0.
    services = planner_required_services(False, False)
    if not sm.all_checks(services) or not all(0 < sm.logMonoTime.get(k, 0) <= now and
                                            now - sm.logMonoTime[k] <= (1_000_000_000 if k == 'liveParameters' else 100_000_000)
                                            for k in services):
      return 0., 0.
    radar = sm['radarState']
    if radar.radarErrors:
      return 0., 0.
    # A longer Aggressive setting keeps the braking preview but does
    # not opt into the one-second gap and pickup adjustments below.
    self.traffic_braking_valid = True
    if fp.tFollow > 1.:
      return 0., 0.
    leads = radar.leadOne, radar.leadTwo
    stamp = sm.logMonoTime['radarState']
    tracks = tuple(l.radarTrackId for l in leads if l.status)
    full = fp.trafficModeBlend == 1.
    comfort, opening = traffic_lead_response(leads, speed, fp.tFollow, cs.aEgo, model.action.desiredAcceleration) if full else (0., 0.)
    allowance, braking, release = traffic_history_weights(leads, speed, fp.tFollow, cs.aEgo, model.action.desiredAcceleration,
                                                         planned=self.a_desired, cruise=cruise)
    paired = previous is not None and 0 < stamp - previous[0] <= 100_000_000 and previous[1] == tracks
    # Ramp in the new distance offset gradually on consecutive observations.
    # Never retain it through a veto, changing track or a transition.
    offset = 0.
    if full and paired:
      # Begin from the existing paired adjustment when acceleration is
      # supported. With a neutral model, wait for a sustained match.
      supported = model.action.desiredAcceleration >= .05
      prior = max(previous[4], min(previous[2], comfort)) if supported else previous[4]
      elapsed = (stamp - previous[0]) * 1e-9
      offset = min(allowance, prior + elapsed * (2. if supported else .30))
    recovery = 0.
    # Only start while easing out of mild braking. End at early pickup
    # or immediately on a lead change, a stale observation or a veto.
    if full and -.25 <= self.a_desired < .25 and (self.a_desired < 0. or (paired and previous[7] > 0.)):
      recovery = traffic_pull_away_weight(leads, speed, fp.tFollow, cs.aEgo, model.action.desiredAcceleration)
    coast = crawl_coast_weight(leads, speed, fp.tFollow, cs.aEgo, model.action.desiredAcceleration, self.a_desired) if full else 0.
    if full and speed < 3.:
      coast = crawl_departure_weight(leads, speed, fp.tFollow, cs.aEgo, model.action.desiredAcceleration, self.a_desired)
    self.traffic_radar = stamp, tracks, comfort, opening, offset, braking, release, recovery, coast, leads[0].vLead, speed, leads[0].dRel
    if (paired and coast and previous[8] and leads[0].vLead > previous[9]
        and (speed >= 3. or (previous[10] < 3. and leads[0].dRel > previous[11]))):
      self.crawl_coast = min(coast, previous[8])
    if not paired:
      return 0., 0.
    self.traffic_recovery = min(previous[7], recovery)
    self.traffic_preview = (min(previous[5], braking), min(previous[6], release))
    return max(min(previous[2], comfort), min(previous[4], offset)), min(previous[3], opening)

  def _departure_initial_accel(self, sm, radar_time, now, max_accel):
    """Reconcile an already moving Camry with the previous creep command once.

    Creep is applied after solving, so the previous trajectory can still start
    at zero when ACC takes over. Only correct that stale initial condition.
    The solver still computes the new target and all stopping constraints.
    """
    reference = self.departure_reference
    self.departure_reference = None
    departure = self.traffic_lead_departure
    if reference is None or not departure.confirmed:
      return self.a_desired
    previous, last_standstill, waiting_for_model = reference
    if (not 0 < radar_time - last_standstill <= departure.MAX_SAMPLE_GAP_NS or
        not 0 < radar_time - departure.last_sample <= departure.MAX_SAMPLE_GAP_NS or
        radar_time - departure.first_sample >= departure.CONFIRM_NS + departure.MAX_RELEASE_NS):
      return self.a_desired

    cs, cc, controls = sm['carState'], sm['carControl'], sm['controlsState']
    fp, model = sm['frogpilotPlan'], sm['modelV2']
    services = ('radarState', 'modelV2', 'carState', 'carControl', 'controlsState', 'frogpilotCarState', 'frogpilotPlan')
    if (not sm.all_checks(list(services)) or
        not all(0 < sm.logMonoTime.get(k, 0) <= now and now - sm.logMonoTime[k] <= departure.MAX_SAMPLE_GAP_NS for k in services) or
        not cs.canValid or cs.gearShifter != 'drive' or cs.standstill or not 0. < cs.vEgo < departure.MAX_CREEP_SPEED or
        cs.gasPressed or cs.brakePressed or cs.brakeHoldActive or cs.parkingBrake or cs.leftBlinker or cs.rightBlinker or
        not controls.enabled or controls.longControlState != LongCtrlState.pid or
        not sm['frogpilotCarState'].trafficMode or
        model.meta.laneChangeState != 'off' or not model.action.longitudinalValid or
        not math.isfinite(model.action.desiredAcceleration) or model.action.desiredAcceleration <= 0. or
        not all(math.isfinite(v) and v > 0. for v in (previous, cs.aEgo, cc.actuators.accel, max_accel, fp.tFollow)) or
        not 0. <= self.a_desired < previous or not cs.vEgo < self.planned_cruise_speed < math.inf):
      return self.a_desired

    leads = (self.lead_one, self.lead_two)
    candidate, ids = departure.departing_lead(leads, cs.vEgo)
    if candidate is None or ids.isdisjoint(departure.track_ids):
      return self.a_desired
    room = STOP_DISTANCE + cs.vEgo * fp.tFollow
    if any(lead.status and (lead.dRel <= room or lead.vLead <= cs.vEgo or lead.aLeadK < 0.) for lead in leads):
      return self.a_desired
    # Wheel motion can precede the model clearing its stop by a few frames.
    # Never alter the solution on those frames. Retry only while the same
    # confirmed creep request still wins and the original stamp is fresh.
    if model.action.shouldStop:
      if waiting_for_model:
        self.departure_reference = reference
      return self.a_desired
    return max(self.a_desired, min(previous, cs.aEgo, cc.actuators.accel, max_accel))

  @staticmethod
  def parse_model(model_msg, model_error, v_ego, taco_tune):
    if (len(model_msg.position.x) == ModelConstants.IDX_N and
      len(model_msg.velocity.x) == ModelConstants.IDX_N and
      len(model_msg.acceleration.x) == ModelConstants.IDX_N):
      x = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.position.x) - model_error * T_IDXS_MPC
      v = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.velocity.x) - model_error
      a = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.acceleration.x)
      j = np.zeros(len(T_IDXS_MPC))
    else:
      x = np.zeros(len(T_IDXS_MPC))
      v = np.zeros(len(T_IDXS_MPC))
      a = np.zeros(len(T_IDXS_MPC))
      j = np.zeros(len(T_IDXS_MPC))

    if taco_tune:
      max_lat_accel = interp(v_ego, [5, 10, 20], [1.5, 2.0, 3.0])
      curvatures = np.interp(T_IDXS_MPC, ModelConstants.T_IDXS, model_msg.orientationRate.z) / np.clip(v, 0.3, 100.0)
      max_v = np.sqrt(max_lat_accel / (np.abs(curvatures) + 1e-3)) - 2.0
      v = np.minimum(max_v, v)

    if len(model_msg.meta.disengagePredictions.gasPressProbs) > 1:
      throttle_prob = model_msg.meta.disengagePredictions.gasPressProbs[1]
    else:
      throttle_prob = 1.0
    return x, v, a, j, throttle_prob

  def update(self, radarless_model, sm, frogpilot_toggles):
    experimental_mode = sm['controlsState'].experimentalMode
    coordinated = coordination_enabled(frogpilot_toggles, experimental_mode, sm['carState'].vEgo)
    was_coordinated = self.coordinated_output is not None
    self.coordinated_output = None
    self.coordinated_valid = True
    self.mpc.mode = 'blended' if experimental_mode and not coordinated else 'acc'

    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX

    v_ego = sm['carState'].vEgo
    v_cruise = get_planned_cruise_speed(sm, self.CP, frogpilot_toggles)
    v_cruise_initialized = sm['controlsState'].vCruise != V_CRUISE_UNSET

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off
    force_slow_decel = sm['controlsState'].forceDecel

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['controlsState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    reset_state = reset_state or not v_cruise_initialized

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # These only shape the acceleration target from radar and the model. The
    # car's own actuator limits still apply, so every car can use them.
    camry_acc = (self.CP.openpilotLongitudinalControl
                 and not (experimental_mode or radarless_model))
    traffic_comfort = traffic_opening = 0.
    self.traffic_braking_valid = False
    self.crawl_coast = 0.
    if camry_acc and not (reset_state or self.fcw):
      traffic_comfort, traffic_opening = self._traffic_response(sm, v_ego, v_cruise, time.monotonic_ns())
    else:
      self.traffic_radar = None
      self.traffic_recovery = 0.
      self.traffic_preview = (0., 0.)

    # Gas override turns long control off. Observe it even on reset frames.
    if not camry_acc:
      self.gas_coast_stamp = None
    coast_after_gas = camry_acc and self._coast_after_gas(sm, frogpilot_toggles, time.monotonic_ns())

    if not experimental_mode:
      accel_limits = [sm['frogpilotPlan'].minAcceleration, sm['frogpilotPlan'].maxAcceleration]
      steer_angle_without_offset = sm['carState'].steeringAngleDeg - sm['liveParameters'].angleOffsetDeg
      pickup = 0.
      if camry_acc and not (reset_state or self.fcw) and self.a_desired > 0.:
        pickup = camry_pickup_allowance(sm, frogpilot_toggles, v_ego, v_cruise, steer_angle_without_offset, time.monotonic_ns(),
                                        traffic_opening=traffic_opening > 0.)
      accel_limits_turns = limit_accel_in_turns(v_ego, steer_angle_without_offset, accel_limits, self.CP, pickup=pickup)
    else:
      accel_limits = [ACCEL_MIN, ACCEL_MAX]
      accel_limits_turns = [ACCEL_MIN, ACCEL_MAX]

    if reset_state:
      self.v_desired_filter.x = v_ego
      # Clip aEgo to cruise limits to prevent large accelerations when becoming active
      self.a_desired = clip(sm['carState'].aEgo, accel_limits[0], accel_limits[1])

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    # Compute model v_ego error
    self.v_model_error = get_speed_error(sm['modelV2'], v_ego)
    x, v, a, j, throttle_prob = self.parse_model(sm['modelV2'], self.v_model_error, v_ego, frogpilot_toggles.taco_tune)
    # Only Experimental Mode can use the model's throttle prediction to limit gas.
    if experimental_mode and starpilot_longitudinal_planner_enabled(frogpilot_toggles):
      self.allow_throttle = self.throttle_permission.update(throttle_prob, v_ego, self.dt, reset=reset_state)
    else:
      self.throttle_permission = ThrottlePermission()
      self.allow_throttle = not experimental_mode or should_allow_throttle(throttle_prob, v_ego)

    if not self.allow_throttle:
      clipped_accel_coast = max(accel_coast, accel_limits_turns[0])
      clipped_accel_coast_interp = interp(v_ego, [MIN_ALLOW_THROTTLE_SPEED, MIN_ALLOW_THROTTLE_SPEED*2], [accel_limits_turns[1], clipped_accel_coast])
      accel_limits_turns[1] = min(accel_limits_turns[1], clipped_accel_coast_interp)

    if coast_after_gas:
      accel_limits_turns[1] = min(0., accel_limits_turns[1])
    self.model_accel_limits = tuple(accel_limits_turns)

    if force_slow_decel:
      v_cruise = 0.0
    self.planned_cruise_speed = v_cruise
    # clip limits, cannot init MPC outside of bounds
    accel_limits_turns[0] = min(accel_limits_turns[0], self.a_desired + 0.05)
    accel_limits_turns[1] = max(accel_limits_turns[1], self.a_desired - 0.05)

    if radarless_model:
      model_leads = list(sm['modelV2'].leadsV3)
      # TODO lead state should be invalidated if its different point than the previous one
      lead_states = [self.lead_one, self.lead_two]
      for index in range(len(lead_states)):
        if len(model_leads) > index:
          normal_distance_offset = max(frogpilot_toggles.increased_stopped_distance + min(10 - v_ego, 0), 0)
          traffic_mode_blend = (sm['frogpilotPlan'].trafficModeBlend
                                if sm.alive['frogpilotPlan'] and sm.valid['frogpilotPlan'] else 0.0)
          distance_offset = blend_traffic_mode_value(normal_distance_offset, 0.0,
                                                     traffic_mode_blend)
          model_lead = model_leads[index]
          lead_states[index].update(model_lead.x[0] - distance_offset, model_lead.y[0], model_lead.v[0], model_lead.a[0], model_lead.prob)
        else:
          lead_states[index].reset()
    else:
      self.lead_one = sm['radarState'].leadOne
      self.lead_two = sm['radarState'].leadTwo

    self.mpc.set_weights(sm['frogpilotPlan'].accelerationJerk, sm['frogpilotPlan'].dangerJerk, sm['frogpilotPlan'].speedJerk, prev_accel_constraint, personality=sm['controlsState'].personality)
    self.mpc.set_accel_limits(accel_limits_turns[0], accel_limits_turns[1])
    fp, controls = sm['frogpilotPlan'], sm['controlsState']
    radar_time = sm.logMonoTime.get('radarState', 0)
    use_moving_profile_gap = (
      self.CP.openpilotLongitudinalControl and
      not experimental_mode and not radarless_model and sm['carControl'].longActive and sm.all_checks(['radarState', 'frogpilotPlan']) and
      radar_time > 0 and abs(sm.logMonoTime['modelV2'] - radar_time) <= 200_000_000 and
      not (reset_state or force_slow_decel or fp.forcingStop or fp.redLight or fp.stopSignConfirmed or fp.mapStopActive)
    )
    traffic_blend = float(np.clip(fp.trafficModeBlend, 0.0, 1.0)) if use_moving_profile_gap and not self.fcw else 0.0
    initial_accel = self.a_desired
    if (self.departure_reference is not None and traffic_blend >= .95 and self.allow_throttle and
        getattr(frogpilot_toggles, 'ragepilot_improved_stop_and_go', False) is True):
      initial_accel = self._departure_initial_accel(sm, radar_time, time.monotonic_ns(), self.model_accel_limits[1])
    else:
      self.departure_reference = None
    if initial_accel > self.a_desired:
      # The previous solution predates the creep request too. Taper the
      # measured correction to zero over the first 0.6 s of the change cost.
      history = self.mpc.prev_a
      floor = initial_accel * np.clip(1. - T_IDXS_MPC / .6, 0., 1.)
      self.mpc.prev_a = np.where(history >= 0., np.maximum(history, floor), history)
    self.mpc.set_cur_state(self.v_desired_filter.x, initial_accel)
    traffic_gap_blend = traffic_blend if 0.0 < v_ego < TRAFFIC_GAP_SPEED_RANGE[1] else 0.0
    cs, model = sm['carState'], sm['modelV2']
    radar_follow = (
      use_moving_profile_gap and not self.fcw and 4.0 <= v_ego <= 35.0 and
      sm.all_checks(['carState', 'carControl', 'controlsState', 'modelV2']) and
      cs.canValid and cs.gearShifter == 'drive' and not cs.standstill and
      not (cs.gasPressed or cs.brakePressed or cs.brakeHoldActive or cs.parkingBrake or cs.leftBlinker or cs.rightBlinker) and
      model.meta.laneChangeState == 'off' and model.action.longitudinalValid and not model.action.shouldStop and
      math.isfinite(model.action.desiredAcceleration)
    )
    rolling_follow = radar_follow and v_ego < 22.0
    # Replace the normal-mode forecast braking bias with StarPilot radar
    # headway. Full Traffic Mode and overrides immediately use the profile.
    lead = self.lead_one
    if (rolling_follow and v_ego > 8.0 and traffic_blend < 1.0 and
        lead.status and lead.radar and lead.radarTrackId >= 0 and lead.modelProb >= .95 and
        abs(lead.yRel) <= 1.0 and lead.dRel > 0.0 and
        all(math.isfinite(value) for value in (lead.dRel, lead.vLead, lead.aLeadK, lead.modelProb))):
      self.approach_headway = radar_approach_headway(fp.tFollow, self.approach_headway, lead, v_ego, traffic_blend,
                                                     self.CP.longitudinalActuatorDelay, self.dt)
    else:
      self.approach_headway = None
    mpc_headway = fp.tFollow if self.approach_headway is None else self.approach_headway

    camry = getattr(self.CP, 'carFingerprint', None) == RAGEPILOT_FINGERPRINT
    radar_frame = sm['radarState'].mdMonoTime
    fresh_frame = camry and 0 < radar_frame <= radar_time <= radar_frame + 100_000_000
    traffic_braking_target = 0.0
    immediate_target = 0.0
    if traffic_blend > 0.0 and not (cs.gasPressed or cs.brakePressed):
      profile_gap = STOP_DISTANCE + v_ego * fp.tFollow
      for lead in (self.lead_one, self.lead_two):
        target = traffic_lead_braking_target(lead, v_ego, fp.tFollow, STOP_DISTANCE, fp.minAcceleration, traffic_blend)
        # Bring in only the extra braking for closure in proportion to
        # model support. Keep the original radar cue at full strength.
        if (fresh_frame and self.traffic_braking_valid and fp.tFollow >= 1. and -6. < model.action.desiredAcceleration < 0.
            and lead.status and self.lead_one.status and traffic_radar_match(lead, self.lead_one, v_ego)):
          reserve = STOP_DISTANCE + braking_distance_difference(lead, v_ego)
          preview = traffic_lead_braking_target(lead, v_ego, fp.tFollow, reserve, fp.minAcceleration, traffic_blend)
          target = min(target, preview * min(1., -model.action.desiredAcceleration))
        if target < 0.0:
          # Use the full cue at the selected gap. With two metres to spare,
          # the optimizer can bring it in over its near-term trajectory.
          room_fraction = clip((lead.dRel - profile_gap) / 2.0, 0.0, 1.0)
          immediate_target = min(immediate_target, target * (1.0 - room_fraction))
          traffic_braking_target = min(traffic_braking_target, target)
    preview_brake, preview_release = self.traffic_preview
    preview_brake *= traffic_blend
    if (radar_follow and controls.personality == log.LongitudinalPersonality.aggressive and
        ((v_ego > 12. and fp.tFollow == 1.) or (traffic_blend == 1. and v_ego < 18. and self.lead_one.aLeadK < -1.5))):
      preview_brake = max(preview_brake, self._rolling_brake(sm, v_ego, radar_time))
    else:
      self.rolling_radar = None
    if radar_follow and preview_brake > 0.:
      # Advance only the soft braking reference. Keep the current state,
      # measured obstacles and authority to request stronger braking intact.
      cue = max(fp.minAcceleration, -preview_brake)
      if cue < traffic_braking_target:
        immediate_target = min(immediate_target, .5 * cue)
        traffic_braking_target = cue
    if traffic_braking_target < 0. or not self.allow_throttle or traffic_blend < 1.:
      traffic_comfort = traffic_opening = 0.
    release_weight = 0.0
    if rolling_follow and traffic_blend > 0.0 and self.allow_throttle and self.a_desired < 0.0 and traffic_braking_target == 0.0:
      model_release = interp(model.action.desiredAcceleration, [-.55, -.25], [0., 1.])
      release_weight = traffic_blend * model_release * opening_lead_relief((self.lead_one, self.lead_two), v_ego, fp.tFollow, STOP_DISTANCE)
      # Use only a fifth of the history adjustment while the lead
      # can still be decelerating. The solver keeps all obstacles.
      if -1.5 <= self.a_desired < 0.:
        release_weight = max(release_weight, .20 * traffic_blend * preview_release)
      # Unwind only residual braking after two radar observations agree
      # on an opening gap beyond the full buffer and the model wants to go.
      if -.25 <= self.a_desired < 0. and model.action.desiredAcceleration > 0.:
        release_weight = max(release_weight, traffic_opening)

    # The normal rolling checks start at 4 m/s. The paired crawl check
    # also covers the last part of a slowdown below that threshold. Reduce
    # only the cost of leaving a prior negative trajectory. The solver keeps
    # the present state, obstacles, braking authority and selected gap.
    if (self.crawl_coast > 0. and traffic_blend == 1. and self.allow_throttle and
        traffic_braking_target == 0. and not self.fcw):
      release_weight = max(release_weight, .60*self.crawl_coast)

    opening_weight = moving_allowance = surplus = 0.
    freeway_brake = closing_reference = 0.
    brake_support = float(model.action.desiredAcceleration < -2.5)
    if (traffic_opening > 0. and self.allow_throttle and 0. < self.a_desired < self.model_accel_limits[1]
        and traffic_braking_target == 0. and getattr(frogpilot_toggles, 'ragepilot_responsive_takeoff', False)):
      opening_weight = traffic_opening
    previous = self.freeway_radar
    self.freeway_radar = None
    if (radar_follow and v_ego > 22. and fp.trafficModeBlend == 0.
        and (mpc_headway == 1. or (fresh_frame and 1. < mpc_headway <= 5.))
        and controls.enabled and controls.personality == log.LongitudinalPersonality.aggressive
        and sm.all_checks(['frogpilotCarState']) and not sm['frogpilotCarState'].trafficMode
        and abs(sm.logMonoTime['modelV2'] - radar_time) <= 100_000_000):
      leads = (self.lead_one, self.lead_two)
      tracks = tuple(freeway_radar_track(lead) for lead in leads)
      # A single acceleration spike must not trigger the early braking ramp.
      slowing = tuple(lead.vLead if lead.status and lead.aLeadK < -1.5 else None for lead in leads)
      # Opening assistance and the moving reference share the same
      # freshness, maneuver, cruise and driver checks. They never stack.
      tracking_speed = max(v_ego, self.v_desired_filter.x)
      opening = extra = excess = closing_offset = 0.
      now = time.monotonic_ns()
      lateral_accel = abs(model.action.desiredCurvature) * tracking_speed**2
      if (mpc_headway == 1. and self.allow_throttle and not cs.steeringPressed and self.model_accel_limits[1] > 0.
          and not sm['frogpilotCarState'].forceCoast and model.meta.turnDirection == 'none'
          and v_cruise > tracking_speed + .5 and lateral_accel < 1.
          and all(0 < sm.logMonoTime.get(k, 0) <= now and now - sm.logMonoTime[k] <= 100_000_000
                  for k in ('radarState', 'modelV2', 'carState', 'carControl', 'controlsState', 'frogpilotPlan', 'frogpilotCarState'))):
        accelerating = lateral_accel < .5 and 0. <= self.a_desired < self.model_accel_limits[1] and model.action.desiredAcceleration >= 0.
        if accelerating:
          opening = freeway_opening_weight(leads, tracking_speed)
        if (not opening and controls.longControlState == LongCtrlState.pid and -.5 <= cs.aEgo <= .5
            and -.4 <= self.a_desired < self.model_accel_limits[1] and model.action.desiredAcceleration >= -.1):
          if fresh_frame and lateral_accel < .5 and not sm['radarState'].radarErrors:
            closing_offset = freeway_closing_reference(leads, tracking_speed)
          if cs.aEgo >= -.15 and self.a_desired >= -.10:
            extra, excess = freeway_gap_adjustments(leads, tracking_speed)
            extra *= interp(lateral_accel, [.5, 1.], [1., 0.])
            if not accelerating:
              excess = 0.
      frame = radar_frame if fresh_frame and not sm['radarState'].radarErrors and 0 <= now - radar_time <= 100_000_000 else 0
      self.freeway_radar = FreewayRadar(radar_time, frame, tracks, slowing, opening, extra, excess, closing_offset)
      if (previous and tracks[0] is not None and previous.tracks == tracks
          and 0 < radar_time - previous.stamp <= 100_000_000):
        opening_weight = min(previous.opening, opening)
        moving_allowance = min(previous.allowance, extra)
        surplus = min(previous.surplus, excess)
        paired = 0 < previous.model_frame < frame <= previous.model_frame + 100_000_000
        if paired:
          closing_reference = min(previous.closing_reference, closing_offset)
        # Only unwind mild residual braking. Never request propulsion here.
        release = (self.allow_throttle and -.25 <= self.a_desired < 0. and model.action.desiredAcceleration >= -.1
                   and v_cruise > v_ego + .5 and self.model_accel_limits[1] > 0. and not sm['frogpilotCarState'].forceCoast)
        freeway_brake, release_weight = freeway_follow_history(
          leads, previous.slowing, tracking_speed, mpc_headway, fp.minAcceleration, release, confirmed_closure=paired)
        traffic_braking_target = min(traffic_braking_target, freeway_brake)
        # With braking already underway the model can still be coasting.
        # Require a second falling lead speed and measured closure before
        # bringing forward any of the existing hard-braking trajectory.
        lead = self.lead_one
        if (paired and freeway_brake < 0. and previous.slowing[0] is not None and lead.vLead < previous.slowing[0]
            and model.action.desiredAcceleration <= 0. and 0 <= now - sm.logMonoTime['modelV2'] <= 100_000_000):
          closing = min(-lead.vRel, v_ego - lead.vLead)
          brake_support = max(brake_support, interp(closing, [1., 2.], [0., 1.]))
    # A cruise-limited node ignores the lead comfort adjustment. Use
    # sustained surplus to ease the cost of changing an existing plan.
    # Never modify measured obstacles, stop constraints or cruise speed.
    traffic_pickup = 0.
    prior, self.surplus_radar = self.surplus_radar, None
    gap_sample, self.gap_sample = self.gap_sample, None
    gap_weight = 0.
    recovery = 0.
    coast, self.opening_coast = self.opening_coast, None
    braking, self.exit_braking = self.exit_braking, None
    previous_exit, self.lead_exit = self.lead_exit, None
    if (radar_follow and controls.personality == log.LongitudinalPersonality.aggressive and controls.enabled
        and controls.longControlState == LongCtrlState.pid and self.allow_throttle and not cs.steeringPressed
        and not sm['frogpilotCarState'].forceCoast and not sm['radarState'].radarErrors
        and not traffic_braking_target and v_cruise > v_ego + 2.
        and model.meta.turnDirection == 'none' and abs(model.action.desiredCurvature)*v_ego**2 < .50
        and sm.all_checks(['frogpilotCarState']) and self.model_accel_limits[1] > 0.):
      now = time.monotonic_ns()
      fresh = all(0 < sm.logMonoTime.get(k, 0) <= now and now-sm.logMonoTime[k] <= 100_000_000
                  for k in ('carState', 'controlsState', 'carControl', 'frogpilotCarState', 'frogpilotPlan', 'modelV2', 'radarState'))
      leads = self.lead_one, self.lead_two
      tracking_speed = max(v_ego, self.v_desired_filter.x)
      # The approach headway may still be extended on the last radar frame.
      # Track that frame separately from the normal one-second pickup logic.
      frame = sm['radarState'].mdMonoTime
      if (fresh and fp.tFollow == 1. and not controls.forceDecel and 0. <= fp.trafficModeBlend <= 1.
          and getattr(frogpilot_toggles, 'ragepilot_responsive_takeoff', False)
          and 8. <= v_ego <= tracking_speed < 18. and 0 < frame <= now and now - frame <= 150_000_000):
        if (self.mpc.source == 'cruise' and -2. < self.a_desired < -.15 and -2.5 < cs.aEgo < 0.
            and -2. < model.action.desiredAcceleration < 0. and len(model.position.x) == ModelConstants.IDX_N
            and model.position.x[-1] >= 5. * tracking_speed):
          self.lead_exit, recovery = lead_exit_coast(previous_exit, leads, tracking_speed, frame, model.action.desiredAcceleration)
        if braking is not None and model.action.desiredAcceleration < 0.:
          if 0 < frame - braking.frame <= 100_000_000 and frame - braking.start <= 1_000_000_000:
            self.mpc.prev_a, self.exit_braking = braking.restore(self.mpc.prev_a, leads, tracking_speed, frame)
      if fresh and mpc_headway == 1.:
        tracks = tuple(freeway_radar_track(lead) for lead in leads)
        if (fp.tFollow == 1. and 0. <= fp.trafficModeBlend < 1. and not controls.forceDecel
            and getattr(frogpilot_toggles, 'ragepilot_responsive_takeoff', False)
            and len(model.position.x) == ModelConstants.IDX_N and model.position.x[-1] >= 6. * tracking_speed):
          weight = opening_coast_weight(leads, tracking_speed, self.a_desired, cs.aEgo, model.action.desiredAcceleration)
          if weight > 0.:
            self.opening_coast = radar_time, tracks, weight, leads[0].dRel
            if coast and coast[1] == tracks and 0 < radar_time - coast[0] <= 100_000_000 and leads[0].dRel > coast[3]:
              recovery = min(weight, coast[2])
        if (fp.tFollow == 1. and fp.trafficModeBlend == 0. and not sm['frogpilotCarState'].trafficMode
            and -.15 <= cs.aEgo < .8 and not controls.forceDecel and not recovery and not release_weight and not opening_weight
            and getattr(frogpilot_toggles, 'ragepilot_responsive_takeoff', False)
            and len(model.position.x) == ModelConstants.IDX_N and model.position.x[-1] >= 6. * tracking_speed
            and 0 < frame <= now and now - frame <= 150_000_000):
          strength = gap_recovery_weight(leads, tracking_speed, model.action.desiredAcceleration)
          if strength:
            self.gap_sample = frame, tracks, strength
            if gap_sample and tracks == gap_sample[1] and 0 < frame - gap_sample[0] <= 100_000_000:
              gap_weight = min(strength, gap_sample[2])
        pickup, easing = rolling_surplus(leads, tracking_speed, mpc_headway,
                                        self.a_desired, cs.aEgo, model.action.desiredAcceleration)
        if traffic_blend or sm['frogpilotCarState'].trafficMode:
          pickup = 0.
        paired = prior and prior[1] == tracks and 0 < radar_time-prior[0] <= 100_000_000
        started = prior[4] if paired and pickup and prior[2] else radar_time
        opening = 0.
        # Supplement a lagging forecast. Avoid stacking pickup when the
        # model already requests as much acceleration as the current plan.
        # Start only while response is mild. Let a confirmed pickup
        # continue through the existing taper on the same opening track.
        if (pickup and 0. <= model.action.desiredAcceleration < self.a_desired
            and (self.a_desired < .30 or (paired and prior[5] > 0.))):
          opening = rolling_opening_weight(leads, tracking_speed, mpc_headway, v_cruise)
        pullaway = rolling_pullaway(leads, tracking_speed, self.a_desired, cs.aEgo, model.action.desiredAcceleration) if pickup else 0.
        excess = 0.
        if (traffic_blend == 1. and sm['frogpilotCarState'].trafficMode and fp.tFollow == 1. and not easing
            and self.traffic_radar is not None and self.traffic_radar[0] == radar_time and not self.traffic_recovery
            and len(model.position.x) == ModelConstants.IDX_N and model.position.x[-1] >= 6. * tracking_speed):
          pullaway = rolling_pullaway(leads, tracking_speed, self.a_desired, cs.aEgo,
                                      model.action.desiredAcceleration, traffic=True)
          if (not (controls.forceDecel or release_weight or pullaway)
              and getattr(frogpilot_toggles, 'ragepilot_responsive_takeoff', False)):
            excess = traffic_surplus_weight(leads, tracking_speed, self.a_desired, cs.aEgo, model.action.desiredAcceleration)
            if paired:
              traffic_pickup = min(excess, prior[7])
        self.surplus_radar = radar_time, tracks, pickup, easing, started, opening, pullaway, excess
        if paired and easing and not pickup:
          release_weight = max(release_weight, .18 * min(easing, prior[3]))
        # Two fresh observations on the same track must support the
        # quicker start. Keep the normal persistence for other surpluses.
        paired_pullaway = min(pullaway, prior[6]) if paired else 0.
        if gap_weight and paired and self.a_desired > 0. and np.all(self.mpc.prev_a[T_IDXS_MPC < 2.] >= 0.):
          history = self.mpc.prev_a
          # Only advance the near-term change cost. Preserve the current node,
          # cruise limit, measured obstacles and braking constraints.
          ceiling = min(.65, self.model_accel_limits[1])
          ramp = np.interp(T_IDXS_MPC, [0., .35, .9, 1.6], [0., 1., 1., 0.])
          self.mpc.prev_a = history + gap_weight * ramp * np.clip(ceiling - history, 0., .05)
        elif (paired and (paired_pullaway or (pickup and radar_time-started >= 150_000_000)) and not opening_weight
            and np.all(self.mpc.prev_a[T_IDXS_MPC < 2.] >= 0.)):
          room = min(pickup, prior[2])
          history = self.mpc.prev_a
          # The steady-gap ceiling can already be below the current plan
          # as the lead pulls away. Use the larger gain only on consecutive
          # opening observations with surplus beyond the full stopping gap.
          weight = min(opening, prior[5])
          ceiling = min((.10 + .25 * weight) * room, self.model_accel_limits[1])
          advance = np.clip(ceiling - history, 0., (.01 + .0125 * weight) * room)
          if paired_pullaway:
            ceiling = min((.55 if traffic_blend else .45) * paired_pullaway, self.model_accel_limits[1])
            advance = np.maximum(advance, np.clip(ceiling - history, 0., .03 * paired_pullaway))
          ramp = np.interp(T_IDXS_MPC, [0., .4, 1., 2.], [0., 1., 1., 0.])
          if np.any(ramp*advance):
            self.mpc.prev_a = history + ramp*advance
            moving_allowance = closing_reference = surplus = 0.

    ramp_fraction = 1.0 - immediate_target / traffic_braking_target if traffic_braking_target < 0.0 else 0.0
    self.traffic_coast_preview = False
    if recovery > 0.:
      # Release only the negative portion of a rising plan. Leave the
      # current node and every positive reference unchanged.
      history = self.mpc.prev_a
      window = (T_IDXS_MPC > 0.) & (T_IDXS_MPC < 1.)
      if np.all(np.diff(history[T_IDXS_MPC <= 1.]) >= 0.):
        advance = recovery * np.where(window, np.clip(-history, 0., .10), 0.)
        if np.any(advance > 0.):
          if self.lead_exit is not None:
            if self.exit_braking is None:
              self.exit_braking = ExitBraking(frame, frame, history.copy(), advance)
            else:
              self.exit_braking = self.exit_braking._replace(remaining=self.exit_braking.remaining + advance)
          self.mpc.prev_a = history + advance
          release_weight = 0.
    if (self.traffic_recovery > 0. and rolling_follow and traffic_blend == 1. and self.allow_throttle
        and traffic_braking_target == 0. and self.model_accel_limits[1] > 0.
        and getattr(frogpilot_toggles, 'ragepilot_responsive_takeoff', False)):
      # Advance a rising plan through zero, preserving the current node
      # and all obstacle costs. Do not combine with another history change.
      history = self.mpc.prev_a
      if np.all(np.diff(history[T_IDXS_MPC <= 1.]) >= 0.):
        future = np.interp(T_IDXS_MPC + .20, T_IDXS_MPC, history)
        ceiling = min(model.action.desiredAcceleration, self.model_accel_limits[1])
        advance = np.clip(np.minimum(future, ceiling) - history, 0., .075)
        window = (T_IDXS_MPC > 0.) & (T_IDXS_MPC < 1.)
        if np.any(advance[window] > 0.):
          self.mpc.prev_a = history + self.traffic_recovery * np.where(window, advance, 0.)
          self.traffic_coast_preview = True
          opening_weight = release_weight = 0.
    if surplus > 0. and self.a_desired > 0. and self.mpc.prev_a[0] > 0. and np.all(self.mpc.prev_a[T_IDXS_MPC < 2.] >= 0.):
      # A lead-only comfort offset cannot affect cruise-limited nodes.
      # Preserve the existing positive plan there instead of stacking the
      # two adjustments. Do not advance zero or negative acceleration.
      history = self.mpc.prev_a
      # At most 0.015 m/s² per update, fading out as the surplus closes.
      increment = np.clip(.05 * surplus - history, 0., .004 * surplus)
      ramp = np.interp(T_IDXS_MPC, [0., .4, 1., 2.], [0., 1., 1., 0.])
      advance = np.where(history > 0., ramp * increment, 0.)
      # A positive plan can already exceed the allowable advance.
      # Only replace the comfort adjustment when history actually changes.
      if np.any(advance > 0.):
        moving_allowance = closing_reference = 0.
        self.mpc.prev_a = history + advance
    elif (opening_weight > 0. or traffic_pickup > 0.) and np.all(self.mpc.prev_a[T_IDXS_MPC < 2.] >= 0.):
      history = self.mpc.prev_a
      future = np.interp(T_IDXS_MPC + DT_MDL, T_IDXS_MPC, history)
      advance = opening_weight * np.where((T_IDXS_MPC > 0.) & (history >= 0.), np.clip(future - history, 0., .025), 0.)
      if traffic_pickup > 0. and np.all(history[T_IDXS_MPC < 2.] > 0.):
        # A shifted forecast alone has no effect on a flat plan. Use
        # verified surplus to raise only the near-term positive reference.
        # Keep the stronger of the two advances without adding them.
        ceiling = min(1., self.model_accel_limits[1])
        ramp = np.interp(T_IDXS_MPC, [0., .30, .8, 1.5], [0., 1., 1., 0.])
        advance = np.maximum(advance, traffic_pickup * ramp * np.clip(ceiling - history, 0., .075))
      self.mpc.prev_a = history + advance

    aggressive_radar = (radar_follow and controls.personality == log.LongitudinalPersonality.aggressive
                        and controls.enabled and controls.longControlState == LongCtrlState.pid and not cs.steeringPressed
                        and not sm['radarState'].radarErrors and model.meta.turnDirection == 'none'
                        and sm.all_checks(['frogpilotCarState']) and not sm['frogpilotCarState'].forceCoast
                        and abs(sm.logMonoTime['modelV2'] - radar_time) <= 100_000_000)
    use_aggressive_buffer = (aggressive_radar and not traffic_braking_target and not sm['frogpilotCarState'].trafficMode
                             and fp.trafficModeBlend == 0. and mpc_headway == fp.tFollow)

    # Advance the hard-braking history only within the existing forecast.
    # Keep the current node and the optimizer's acceleration limits.
    lead = self.lead_one
    if (aggressive_radar and ((fp.tFollow == 1. and preview_brake > 0.) or freeway_brake < 0.)
        and traffic_braking_target < 0. and self.a_desired < -.10 and brake_support > 0.
        and freeway_radar_track(lead) is not None and lead.aLeadK < -3. and lead.dRel < v_ego + STOP_DISTANCE + 1.
        and lead.vRel < -.25 and abs(lead.vRel - (lead.vLead - v_ego)) <= .35):
      history = self.mpc.prev_a
      future = np.interp(T_IDXS_MPC + 1., T_IDXS_MPC, history)
      advance = np.clip(history - future, 0., .30)
      ramp = np.interp(T_IDXS_MPC, [0., DT_MDL, 1., 1.5], [0., 1., 1., 0.])
      self.mpc.prev_a = history - ramp * advance * brake_support * interp(-self.a_desired, [.10, 1.], [0., 1.])

    crawl = (traffic_blend == 1. and self.traffic_radar is not None and .4 < v_ego < 6. and
             not traffic_braking_target and not release_weight and self.allow_throttle)
    if crawl or (aggressive_radar and fp.tFollow == 1. and 10. < v_ego < 14.):
      traffic_comfort = max(traffic_comfort, self._slow_approach(sm, v_ego, radar_time, crawl))
    else:
      self.slow_sample = None

    lead_accel_weight = 1.
    if (aggressive_radar and fp.tFollow == 1. and not sm['frogpilotCarState'].trafficMode
        and 12. < v_ego < 18. and abs(model.action.desiredCurvature)*v_ego**2 < .35):
      now = time.monotonic_ns()
      if all(0 < sm.logMonoTime.get(k, 0) <= now and now-sm.logMonoTime[k] <= 100_000_000
             for k in ('carState', 'controlsState', 'carControl', 'frogpilotCarState', 'frogpilotPlan', 'modelV2', 'radarState')):
        leads = (self.lead_one, self.lead_two)
        if model.action.desiredAcceleration < 0.:
          lead_accel_weight = short_gap_accel_weight(leads, v_ego, model.action.desiredAcceleration)
        # Adjust only lead-limited comfort nodes. The MPC also limits the
        # allowance to the existing moving reduction for each lead.
        if use_aggressive_buffer and self.allow_throttle:
          moving_allowance = matched_city_allowance(leads, v_ego, model.action.desiredAcceleration)

    # Radar range and closing speed set the Aggressive approach to a steady, tracked lead.
    # A braking cue, FCW, a model stop or a failed radar check keeps the stock reference,
    # and it returns progressively while the model asks for firm braking.
    closing_brake = 0.
    if aggressive_radar and not traffic_braking_target and not self.fcw:
      model_agrees = interp(model.action.desiredAcceleration, [-1.5, -1.], [0., 1.])
      closing_brake = COMFORT_BRAKE + model_agrees * (closing_brake_at(v_ego) - COMFORT_BRAKE)

    self.mpc.update(self.lead_one, self.lead_two, v_cruise, x, v, a, j, radarless_model, mpc_headway,
                    sm['frogpilotCarState'].trafficMode, personality=controls.personality,
                    use_moving_profile_gap=use_moving_profile_gap, moving_allowance=moving_allowance,
                    use_aggressive_buffer=use_aggressive_buffer, closing_reference=closing_reference, lead_accel_weight=lead_accel_weight,
                    closing_brake=closing_brake,
                    traffic_gap_blend=traffic_gap_blend, traffic_comfort=traffic_comfort,
                    traffic_braking_target=traffic_braking_target, braking_ramp_fraction=ramp_fraction, rolling_release_weight=release_weight)

    self.a_desired_trajectory_full = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Interpolate 0.05 seconds and save as starting point for next iteration
    a_prev = self.a_desired
    self.a_desired = float(interp(self.dt, CONTROL_N_T_IDX, self.a_desired_trajectory))
    if coordinated:
      if not was_coordinated:
        self.coordinator.reset(a_prev)
      elif reset_state:
        self.coordinator.cruise_accel = a_prev
      mpc_accel, mpc_stop = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory,
                                              action_t=self.CP.longitudinalActuatorDelay + DT_MDL,
                                              vEgoStopping=frogpilot_toggles.vEgoStopping)
      try:
        self.coordinated_output = self.coordinator.update(
          mpc_accel=mpc_accel, mpc_stop=mpc_stop, mpc_source=self.mpc.source, action=sm['modelV2'].action,
          v_ego=v_ego, v_cruise=v_cruise, minimum=self.model_accel_limits[0], maximum=self.model_accel_limits[1],
          strength=getattr(frogpilot_toggles, 'ragepilot_pickup_strength', 'brisk'),
          dt=self.dt, boost_enabled=getattr(frogpilot_toggles, 'ragepilot_accel_boost', False) is True,
          enabled=sm['controlsState'].enabled and v_cruise_initialized and not force_slow_decel,
          gas_pressed=sm['carState'].gasPressed, brake_pressed=sm['carState'].brakePressed)
        self.a_desired = self.coordinated_output[0]
      except ValueError:
        self.coordinated_valid = False
    else:
      self.coordinator.reset(self.a_desired)
    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.a_desired + a_prev) / 2.0

  def publish(self, classic_model, radarless_model, sm, pm, frogpilot_toggles):
    plan_send = messaging.new_message('longitudinalPlan')

    required_services = planner_required_services(sm['controlsState'].experimentalMode, radarless_model)
    plan_send.valid = sm.all_checks(service_list=required_services)

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = self.lead_one.status
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    if classic_model:
      a_target, should_stop = get_accel_from_plan_classic(self.CP, longitudinalPlan.speeds, longitudinalPlan.accels, vEgoStopping=frogpilot_toggles.vEgoStopping)
    else:
      action_t = self.CP.longitudinalActuatorDelay + DT_MDL
      a_target, should_stop = get_accel_from_plan(longitudinalPlan.speeds, longitudinalPlan.accels,
                                                  action_t=action_t, vEgoStopping=frogpilot_toggles.vEgoStopping)
      # Use the rising solution only to release the last of the brake.
      # Preserve the MPC state, stop decision and first positive command.
      if (self.traffic_coast_preview and plan_send.valid and self.mpc.solution_status == 0 and not (self.fcw or should_stop)
          and -.25 < a_target < 0. and np.all(np.diff(self.a_desired_trajectory[np.asarray(CONTROL_N_T_IDX) <= .5]) >= 0.)
          and all(0 <= plan_send.logMonoTime - sm.logMonoTime[k] <= 100_000_000 for k in ('radarState', 'modelV2'))):
        preview = interp(action_t + .12, CONTROL_N_T_IDX, self.a_desired_trajectory)
        a_target = max(a_target, min(0., preview, a_target + .05))
    longitudinalPlan.aTarget = float(a_target)
    longitudinalPlan.shouldStop = bool(should_stop)
    if coordination_enabled(frogpilot_toggles, sm['controlsState'].experimentalMode, sm['carState'].vEgo):
      if self.coordinated_valid and self.coordinated_output is not None:
        a_target, should_stop, longitudinalPlan.longitudinalPlanSource = self.coordinated_output
        longitudinalPlan.aTarget = float(a_target)
        longitudinalPlan.shouldStop = bool(should_stop)
      else:
        plan_send.valid = False
    elif is_modern_model(frogpilot_toggles) and sm['controlsState'].experimentalMode:
      try:
        a_target, should_stop = combine_longitudinal(
          a_target, should_stop, sm['modelV2'].action, *self.model_accel_limits)
        longitudinalPlan.aTarget = float(a_target)
        longitudinalPlan.shouldStop = bool(should_stop)
      except ValueError:
        # Reject a stale legacy publisher or non-finite action during a model
        # transition. Never treat a missing new field as a valid zero action.
        plan_send.valid = False

    cs, fp, model = sm['carState'], sm['frogpilotPlan'], sm['modelV2']
    radar_time = sm.logMonoTime.get('radarState', 0)
    creep_allowed = (
      getattr(self.CP, 'carFingerprint', None) == RAGEPILOT_FINGERPRINT and self.CP.openpilotLongitudinalControl and
      getattr(frogpilot_toggles, 'ragepilot_improved_stop_and_go', False) is True and not radarless_model and
      plan_send.valid and sm.all_checks(['radarState', 'controlsState']) and
      0 <= plan_send.logMonoTime - radar_time <= TrafficLeadDeparture.MAX_SAMPLE_GAP_NS and
      sm['frogpilotCarState'].trafficMode and fp.trafficModeBlend >= 0.95 and
      cs.canValid and cs.gearShifter == 'drive' and sm['carControl'].longActive and math.isfinite(cs.vEgo) and cs.vEgo >= -.05 and
      not (cs.brakePressed or cs.gasPressed or cs.brakeHoldActive or cs.parkingBrake or cs.leftBlinker or cs.rightBlinker) and
      self.allow_throttle and not self.fcw and not sm['controlsState'].forceDecel and
      not (fp.forcingStop or fp.redLight or fp.stopSignConfirmed or fp.mapStopActive) and
      math.isfinite(self.planned_cruise_speed) and self.planned_cruise_speed > max(.25, cs.vEgo) and self.model_accel_limits[1] > .15 and
      math.isfinite(longitudinalPlan.aTarget) and longitudinalPlan.aTarget >= -.15 and model.meta.laneChangeState == 'off' and
      model.action.longitudinalValid and math.isfinite(model.action.desiredAcceleration) and model.action.desiredAcceleration >= -.15
    )
    controls = sm['controlsState']
    creep_accel = self.traffic_lead_departure.update(
      allowed=creep_allowed, standstill=cs.standstill and abs(cs.vEgo) < frogpilot_toggles.vEgoStopping,
      speed=max(0.0, cs.vEgo), leads=(self.lead_one, self.lead_two), radar_time=radar_time,
      holding_stop=(controls.personality == log.LongitudinalPersonality.aggressive and
                    longitudinalPlan.shouldStop and model.action.shouldStop),
      model_departing=(creep_allowed and not model.action.shouldStop and model.action.desiredAcceleration > 0. and
                       0 <= plan_send.logMonoTime - longitudinalPlan.modelMonoTime <= TrafficLeadDeparture.MAX_SAMPLE_GAP_NS))
    # The release decision and moving handoff remain independent. Advance
    # only a positive, already released standstill plan in Aggressive traffic.
    if creep_accel is not None:
      services = ['carState', 'carControl', 'controlsState', 'frogpilotPlan', 'frogpilotCarState', 'radarState', 'modelV2']
      eligible = (cs.standstill and abs(cs.vEgo) < .05 and not cs.steeringPressed and abs(cs.steeringAngleDeg) <= 20.
                  and controls.enabled and not controls.experimentalMode and controls.longControlState == LongCtrlState.pid
                  and controls.personality == log.LongitudinalPersonality.aggressive
                  and getattr(frogpilot_toggles, 'ragepilot_responsive_takeoff', False) is True
                  and not (longitudinalPlan.shouldStop or model.action.shouldStop or sm['frogpilotCarState'].forceCoast)
                  and model.action.desiredAcceleration > .05 and abs(model.action.desiredCurvature) <= .004
                  and model.meta.turnDirection == 'none' and sm.all_checks(services)
                  and all(0 < sm.logMonoTime.get(k, 0) <= plan_send.logMonoTime and
                          plan_send.logMonoTime-sm.logMonoTime[k] <= 150_000_000 for k in services))
      launch = self.traffic_lead_departure.confirmed_launch(eligible, (self.lead_one, self.lead_two), longitudinalPlan.aTarget)
      cruise_accel = (self.planned_cruise_speed - max(0.0, cs.vEgo)) / (self.CP.longitudinalActuatorDelay + DT_MDL)
      creep_target = min(creep_accel, cruise_accel, self.model_accel_limits[1])
      if longitudinalPlan.shouldStop or longitudinalPlan.aTarget < creep_target:
        if cs.standstill:
          self.departure_reference = (creep_target, radar_time, model.action.shouldStop)
        elif self.departure_reference is not None:
          previous, stamp, waiting_for_model = self.departure_reference
          self.departure_reference = (min(previous, creep_target), stamp, waiting_for_model)
      else:
        self.departure_reference = None
      longitudinalPlan.aTarget = float(creep_target if longitudinalPlan.shouldStop else max(longitudinalPlan.aTarget, creep_target))
      if launch is not None:
        longitudinalPlan.aTarget = max(longitudinalPlan.aTarget, min(launch, cruise_accel, self.model_accel_limits[1]))
      longitudinalPlan.shouldStop = False
      longitudinalPlan.hasLead = True
      longitudinalPlan.longitudinalPlanSource = ('lead0' if self.lead_one.status and
                                                  self.lead_one.radarTrackId == self.traffic_lead_departure.track_id else 'lead1')
    else:
      self.departure_reference = None

    # A short-lived switch to cruise can otherwise release a stationary
    # hold even when the next model plan requests stopping again.
    stationary = (getattr(self.CP, 'carFingerprint', None) == RAGEPILOT_FINGERPRINT and
                  self.CP.openpilotLongitudinalControl and getattr(frogpilot_toggles, 'conditional_experimental_mode', False) and
                  controls.enabled and sm['carControl'].longActive and cs.standstill and cs.gearShifter == 'drive' and
                  not (cs.gasPressed or cs.brakePressed or cs.parkingBrake or cs.brakeHoldActive) and
                  creep_accel is None and not (self.lead_one.status or self.lead_two.status))
    stamp = longitudinalPlan.modelMonoTime
    holding = self.stop_release.update(
      active=stationary, valid=plan_send.valid and cs.canValid and 0 <= plan_send.logMonoTime - stamp <= 150_000_000,
      stamp=stamp, model_stop=controls.experimentalMode, should_stop=longitudinalPlan.shouldStop,
      cruise=self.allow_throttle and not (controls.forceDecel or fp.forcingStop or fp.redLight or fp.mapStopActive or fp.stopSignConfirmed)
      and not (model.action.longitudinalValid and model.action.shouldStop)
      and math.isfinite(longitudinalPlan.aTarget) and longitudinalPlan.aTarget > 0.)
    # A lead can stop again after confirming a release but before our
    # wheels turn. The previous solution may still request acceleration.
    # Keep the stationary hold while both radar and model report a stop.
    if (creep_accel is None and cs.standstill and abs(cs.vEgo) < .05 and
        getattr(self.CP, 'carFingerprint', None) == RAGEPILOT_FINGERPRINT and self.CP.openpilotLongitudinalControl and
        getattr(frogpilot_toggles, 'ragepilot_improved_stop_and_go', False) is True and not radarless_model and
        controls.personality == log.LongitudinalPersonality.aggressive and controls.enabled and sm['carControl'].longActive and
        sm['frogpilotCarState'].trafficMode and fp.trafficModeBlend >= .95 and cs.canValid and cs.gearShifter == 'drive' and
        not (cs.brakePressed or cs.gasPressed or cs.brakeHoldActive or cs.parkingBrake) and
        model.action.longitudinalValid and model.action.shouldStop and plan_send.valid and
        sm.all_checks(['carState', 'carControl', 'modelV2', 'radarState', 'controlsState', 'frogpilotCarState', 'frogpilotPlan']) and
        0 <= plan_send.logMonoTime-stamp <= 150_000_000 and 0 <= plan_send.logMonoTime-radar_time <= 150_000_000):
      holding |= any(lead.status and lead.radar and lead.radarTrackId >= 0 and .95 <= lead.modelProb <= 1. and
                     0. < lead.dRel <= STOP_DISTANCE+1. and abs(lead.yRel) <= 1. and abs(lead.vLead) < .25 and
                     abs(lead.vRel) < .25 for lead in (self.lead_one, self.lead_two))
    if holding:
      longitudinalPlan.shouldStop = True
      longitudinalPlan.aTarget = min(0., longitudinalPlan.aTarget)

    longitudinalPlan.allowBrake = True
    longitudinalPlan.allowThrottle = self.allow_throttle and not holding

    pm.send('longitudinalPlan', plan_send)
