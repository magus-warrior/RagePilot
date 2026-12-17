#!/usr/bin/env python3
import numpy as np

from cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  COMFORT_BRAKE, STOP_DISTANCE, aggressive_surplus_reduction, desired_follow_distance, get_jerk_factor, get_T_FOLLOW,
  moving_lead_comfort_reduction,
)

from openpilot.selfdrive.frogpilot.frogpilot_variables import CITY_SPEED_LIMIT
from openpilot.selfdrive.frogpilot.toadpilot import TOADPILOT_FINGERPRINT

TRAFFIC_MODE_BP = [0., CITY_SPEED_LIMIT]
TRAFFIC_MODE_BLEND_TIME = 2.0


def camry_traffic_follow(speed, traffic, normal):
  """Restore the selected driving headway progressively as traffic gets moving."""
  moving = float(np.interp(speed, [2., 6.], [0., 1.]))
  return traffic + moving * max(0., normal - traffic)


class FrogPilotFollowing:
  def __init__(self, FrogPilotPlanner):
    self.frogpilot_planner = FrogPilotPlanner

    self.following_lead = False
    self.slower_lead = False

    self.acceleration_jerk = 0
    self.danger_jerk = 0
    self.desired_follow_distance = 0
    self.speed_jerk = 0
    self.t_follow = 0
    self.traffic_mode_blend = 0.0

  def update(self, aEgo, controlsState, frogpilotCarState, lead_distance, v_ego, frogpilot_toggles):
    if controlsState.enabled:
      if aEgo >= 0:
        normal_acceleration_jerk, normal_danger_jerk, normal_speed_jerk = get_jerk_factor(
          frogpilot_toggles.aggressive_jerk_acceleration, frogpilot_toggles.aggressive_jerk_danger, frogpilot_toggles.aggressive_jerk_speed,
          frogpilot_toggles.standard_jerk_acceleration, frogpilot_toggles.standard_jerk_danger, frogpilot_toggles.standard_jerk_speed,
          frogpilot_toggles.relaxed_jerk_acceleration, frogpilot_toggles.relaxed_jerk_danger, frogpilot_toggles.relaxed_jerk_speed,
          frogpilot_toggles.custom_personalities, controlsState.personality
        )
      else:
        normal_acceleration_jerk, normal_danger_jerk, normal_speed_jerk = get_jerk_factor(
          frogpilot_toggles.aggressive_jerk_deceleration, frogpilot_toggles.aggressive_jerk_danger, frogpilot_toggles.aggressive_jerk_speed_decrease,
          frogpilot_toggles.standard_jerk_deceleration, frogpilot_toggles.standard_jerk_danger, frogpilot_toggles.standard_jerk_speed_decrease,
          frogpilot_toggles.relaxed_jerk_deceleration, frogpilot_toggles.relaxed_jerk_danger, frogpilot_toggles.relaxed_jerk_speed_decrease,
          frogpilot_toggles.custom_personalities, controlsState.personality
        )
      normal_t_follow = get_T_FOLLOW(
        frogpilot_toggles.aggressive_follow,
        frogpilot_toggles.standard_follow,
        frogpilot_toggles.relaxed_follow,
        frogpilot_toggles.custom_personalities, controlsState.personality
      )

      if aEgo >= 0:
        traffic_acceleration_jerk = float(np.interp(v_ego, TRAFFIC_MODE_BP, frogpilot_toggles.traffic_mode_jerk_acceleration))
        traffic_speed_jerk = float(np.interp(v_ego, TRAFFIC_MODE_BP, frogpilot_toggles.traffic_mode_jerk_speed))
      else:
        traffic_acceleration_jerk = float(np.interp(v_ego, TRAFFIC_MODE_BP, frogpilot_toggles.traffic_mode_jerk_deceleration))
        traffic_speed_jerk = float(np.interp(v_ego, TRAFFIC_MODE_BP, frogpilot_toggles.traffic_mode_jerk_speed_decrease))
      traffic_danger_jerk = float(np.interp(v_ego, TRAFFIC_MODE_BP, frogpilot_toggles.traffic_mode_jerk_danger))
      traffic_t_follow = float(np.interp(v_ego, TRAFFIC_MODE_BP, frogpilot_toggles.traffic_mode_follow))

      if getattr(frogpilot_toggles, 'car_model', None) == TOADPILOT_FINGERPRINT:
        traffic_t_follow = camry_traffic_follow(v_ego, traffic_t_follow, normal_t_follow)

      blend_step = DT_MDL / TRAFFIC_MODE_BLEND_TIME
      blend_target = 1.0 if frogpilotCarState.trafficMode else 0.0
      self.traffic_mode_blend = float(np.clip(blend_target, self.traffic_mode_blend - blend_step,
                                             self.traffic_mode_blend + blend_step))
      blend = self.traffic_mode_blend
      self.base_acceleration_jerk = float(np.interp(blend, [0.0, 1.0], [normal_acceleration_jerk, traffic_acceleration_jerk]))
      self.base_danger_jerk = float(np.interp(blend, [0.0, 1.0], [normal_danger_jerk, traffic_danger_jerk]))
      self.base_speed_jerk = float(np.interp(blend, [0.0, 1.0], [normal_speed_jerk, traffic_speed_jerk]))
      self.t_follow = float(np.interp(blend, [0.0, 1.0], [normal_t_follow, traffic_t_follow]))
    else:
      self.traffic_mode_blend = 0.0
      self.base_acceleration_jerk = 0
      self.base_danger_jerk = 0
      self.base_speed_jerk = 0
      self.t_follow = 0

    self.acceleration_jerk = self.base_acceleration_jerk
    self.danger_jerk = self.base_danger_jerk
    self.speed_jerk = self.base_speed_jerk

    self.following_lead = self.frogpilot_planner.tracking_lead and lead_distance < (self.t_follow + 1) * v_ego

    if controlsState.enabled and self.frogpilot_planner.tracking_lead:
      lead = self.frogpilot_planner.lead_one
      self.update_follow_values(lead_distance, v_ego, lead.vLead, frogpilot_toggles)
      distance = desired_follow_distance(v_ego, lead.vLead, self.t_follow)
      if (getattr(frogpilot_toggles, 'car_model', None) == TOADPILOT_FINGERPRINT
          and controlsState.personality == log.LongitudinalPersonality.aggressive
          and not getattr(controlsState, 'experimentalMode', False)):
        # Tracking is filtered and can outlive the observation. Do not
        # display a stopping distance to a missing, zero-speed lead.
        if not getattr(lead, 'status', True):
          distance = 0.
        elif getattr(lead, 'radar', False):
          offset = moving_lead_comfort_reduction(lead, v_ego, self.t_follow)
          if not frogpilotCarState.trafficMode and self.traffic_mode_blend == 0.:
            offset = max(offset, aggressive_surplus_reduction(lead, v_ego, self.t_follow))
          distance = max(0., distance - offset)
      self.desired_follow_distance = int(distance)
    else:
      self.desired_follow_distance = 0

  def update_follow_values(self, lead_distance, v_ego, v_lead, frogpilot_toggles):
    # Offset by FrogAi for FrogPilot for a more natural approach to a faster lead
    if frogpilot_toggles.human_following and v_lead > v_ego:
      distance_factor = max(lead_distance - (v_ego * self.t_follow), 1)
      standstill_offset = max(STOP_DISTANCE - v_ego, 1)
      acceleration_offset = float(np.clip((v_lead - v_ego) * standstill_offset - COMFORT_BRAKE, 1, distance_factor))
      self.acceleration_jerk /= standstill_offset
      self.speed_jerk /= standstill_offset
      # Do not shorten the Camry's chosen gap during a brief lead pull-away.
      # The lead can slow again before the follower has finished accelerating.
      if getattr(frogpilot_toggles, 'car_model', None) != TOADPILOT_FINGERPRINT:
        self.t_follow /= acceleration_offset

    # Offset by FrogAi for FrogPilot for a more natural approach to a slower lead
    if (frogpilot_toggles.conditional_slower_lead or frogpilot_toggles.human_following) and v_lead < v_ego:
      distance_factor = max(lead_distance - (v_lead * self.t_follow), 1)
      far_lead_offset = max(v_lead - CITY_SPEED_LIMIT, 1)
      braking_offset = float(np.clip(min(v_ego - v_lead, v_lead) * far_lead_offset - COMFORT_BRAKE, 1, distance_factor))
      # The MPC already accounts for closing speed in its stopping distance.
      # Shortening the Camry's chosen headway here defers braking until the
      # gap is small, then restores the full headway just as speeds match.
      if frogpilot_toggles.human_following and getattr(frogpilot_toggles, 'car_model', None) != TOADPILOT_FINGERPRINT:
        self.t_follow /= braking_offset
      self.slower_lead = braking_offset / far_lead_offset > 1
