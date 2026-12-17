#!/usr/bin/env python3
import numpy as np

from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN, get_max_accel

from openpilot.selfdrive.frogpilot.controls.lib.auto_traffic_mode import blend_traffic_mode_value
from openpilot.selfdrive.frogpilot.frogpilot_variables import CITY_SPEED_LIMIT

A_CRUISE_MIN_ECO =   A_CRUISE_MIN / 2
A_CRUISE_MIN_SPORT = A_CRUISE_MIN * 2

                       # MPH = [0.0,  11,  22,  34,  45,  56,  89]
A_CRUISE_MAX_BP_CUSTOM =       [0.0,  5., 10., 15., 20., 25., 40.]
A_CRUISE_MAX_VALS_ECO =        [2.0, 1.5, 1.0, 0.8, 0.6, 0.4, 0.2]
A_CRUISE_MAX_VALS_SPORT =      [3.0, 2.5, 2.0, 1.5, 1.0, 0.8, 0.6]
A_CRUISE_MAX_VALS_SPORT_PLUS = [4.0, 3.5, 3.0, 2.5, 2.0, 1.5, 1.0]

def get_max_accel_eco(v_ego):
  return float(np.interp(v_ego, A_CRUISE_MAX_BP_CUSTOM, A_CRUISE_MAX_VALS_ECO))

def get_max_accel_sport(v_ego):
  return float(np.interp(v_ego, A_CRUISE_MAX_BP_CUSTOM, A_CRUISE_MAX_VALS_SPORT))

def get_max_accel_sport_plus(v_ego):
  return float(np.interp(v_ego, A_CRUISE_MAX_BP_CUSTOM, A_CRUISE_MAX_VALS_SPORT_PLUS))

def get_max_accel_low_speeds(max_accel, v_cruise):
  return float(np.interp(v_cruise, [0., CITY_SPEED_LIMIT / 2, CITY_SPEED_LIMIT], [max_accel / 4, max_accel / 2, max_accel]))

def get_max_accel_ramp_off(max_accel, v_cruise, v_ego, *, clear_sport=False):
  # Reach the profile ceiling sooner while keeping the last 0.5 m/s
  # unchanged. The ceiling and zero at the target are shared by both curves.
  error = v_cruise - v_ego
  if clear_sport:
    error += .35 * max(0., error - .5)
  return float(np.interp(error, [0., 1., 5., 10.], [0., 0.5, 1.0, max_accel]))

def get_max_allowed_accel(v_ego):
  return float(np.interp(v_ego, [0., 5., 20.], [4.0, 4.0, 2.0]))  # ISO 15622:2018

def opening_follow_limit(speed, cruise, radar, model, profile_limit):
  """Include measured opening speed in the Human Acceleration lead estimate."""
  if not (24. <= speed <= 33. and speed + 4. < cruise <= 42. and radar.leadOne.status
          and not radar.radarErrors and model.meta.turnDirection == 'none'
          and abs(model.action.desiredCurvature) * speed**2 < .4 and model.action.desiredAcceleration > .15):
    return profile_limit
  weight = min(1., (cruise-speed-4.) / 2., (model.action.desiredAcceleration-.15) / .15)
  for lead in (radar.leadOne, radar.leadTwo):
    if not lead.status:
      continue
    if not (lead.radar and lead.radarTrackId >= 0 and .95 <= lead.modelProb <= 1. and abs(lead.yRel) <= 1.
            and speed + 12. < lead.dRel < 90. and 0. < lead.vRel < 5.
            and abs(lead.vLead-speed-lead.vRel) <= .3 and 0. <= lead.aLeadK < 2.):
      return profile_limit
    weight = min(weight, (lead.dRel-speed-12.) / 5., max(0., min(lead.vRel, lead.vLead-speed) / 1.5))
  # The resolved cruise target and the steering-dependent limit still
  # apply. Do not add to a higher request from an accelerating lead.
  return max(profile_limit, get_max_accel_sport(speed) + .45 * weight)


class FrogPilotAcceleration:
  def __init__(self, FrogPilotPlanner):
    self.frogpilot_planner = FrogPilotPlanner

    self.max_accel = 0
    self.min_accel = 0
    self.opening_sample = None

  def update(self, frogpilotCarState, v_ego, frogpilot_toggles, *, clear_cruise=False, opening=None):
    previous, self.opening_sample = self.opening_sample, None
    eco_gear = frogpilotCarState.ecoGear
    sport_gear = frogpilotCarState.sportGear

    if frogpilot_toggles.map_acceleration and (eco_gear or sport_gear):
      if eco_gear:
        normal_max_accel = get_max_accel_eco(v_ego)
      else:
        if frogpilot_toggles.sport_plus:
          normal_max_accel = get_max_accel_sport_plus(v_ego)
        else:
          normal_max_accel = get_max_accel_sport(v_ego)
    else:
      if frogpilot_toggles.acceleration_profile == 1:
        normal_max_accel = get_max_accel_eco(v_ego)
      elif frogpilot_toggles.acceleration_profile == 2:
        normal_max_accel = get_max_accel_sport(v_ego)
      elif frogpilot_toggles.sport_plus:
        normal_max_accel = get_max_accel_sport_plus(v_ego)
      else:
        normal_max_accel = get_max_accel(v_ego)

    traffic_max_accel = get_max_accel(v_ego)

    if frogpilot_toggles.human_acceleration:
      if self.frogpilot_planner.frogpilot_following.following_lead:
        normal_max_accel = float(np.clip(self.frogpilot_planner.lead_one.aLeadK, normal_max_accel,
                                         get_max_allowed_accel(v_ego)))
      if opening is not None and frogpilot_toggles.acceleration_profile == 2 and not frogpilot_toggles.map_acceleration:
        radar, model = opening
        limit = opening_follow_limit(v_ego, self.frogpilot_planner.v_cruise, radar, model, normal_max_accel)
        if limit > normal_max_accel and radar.mdMonoTime > 0:
          tracks = tuple(lead.radarTrackId for lead in (radar.leadOne, radar.leadTwo) if lead.status)
          self.opening_sample = radar.mdMonoTime, tracks, limit
          if previous and previous[1] == tracks and 0 < radar.mdMonoTime-previous[0] <= 100_000_000:
            normal_max_accel = max(normal_max_accel, min(limit, previous[2]))
      normal_max_accel = min(get_max_accel_low_speeds(normal_max_accel, self.frogpilot_planner.v_cruise),
                             normal_max_accel)
      clear_sport = clear_cruise and frogpilot_toggles.acceleration_profile == 2 and not frogpilot_toggles.map_acceleration
      normal_max_accel = min(get_max_accel_ramp_off(normal_max_accel, self.frogpilot_planner.v_cruise, v_ego, clear_sport=clear_sport),
                             normal_max_accel)
      traffic_max_accel = min(get_max_accel_low_speeds(traffic_max_accel, self.frogpilot_planner.v_cruise),
                              traffic_max_accel)
      traffic_max_accel = min(get_max_accel_ramp_off(traffic_max_accel, self.frogpilot_planner.v_cruise, v_ego),
                              traffic_max_accel)

    if getattr(frogpilot_toggles, "toadpilot_responsive_takeoff", False):
      # Keep the selected Human Acceleration/profile ceiling in traffic. This
      # is a ceiling, not a forced acceleration: the lead-aware MPC still
      # chooses the trajectory and every stop/brake gate remains downstream.
      self.max_accel = normal_max_accel
    else:
      self.max_accel = blend_traffic_mode_value(normal_max_accel, traffic_max_accel,
                                                self.frogpilot_planner.frogpilot_following.traffic_mode_blend)

    if frogpilotCarState.forceCoast:
      self.min_accel = A_CRUISE_MIN_ECO
    elif frogpilot_toggles.map_deceleration and (eco_gear or sport_gear):
      if eco_gear:
        self.min_accel = A_CRUISE_MIN_ECO
      else:
        self.min_accel = A_CRUISE_MIN_SPORT
    else:
      if frogpilot_toggles.deceleration_profile == 1:
        self.min_accel = A_CRUISE_MIN_ECO
      elif frogpilot_toggles.deceleration_profile == 2:
        self.min_accel = A_CRUISE_MIN_SPORT
      else:
        self.min_accel = A_CRUISE_MIN
