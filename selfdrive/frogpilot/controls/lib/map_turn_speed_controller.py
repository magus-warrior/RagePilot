#!/usr/bin/env python3
# PFEIFER - MTSC - Modified by FrogAi for FrogPilot
import json
import math

from openpilot.selfdrive.frogpilot.frogpilot_utilities import calculate_distance_to_point
from openpilot.selfdrive.frogpilot.frogpilot_variables import PLANNER_TIME, TO_RADIANS, params_memory

def calculate_curvature(p1, p2, p3):
  lat1, lon1 = p1
  lat2, lon2 = p2
  lat3, lon3 = p3

  lat1_rad, lon1_rad = lat1 * TO_RADIANS, lon1 * TO_RADIANS
  lat2_rad, lon2_rad = lat2 * TO_RADIANS, lon2 * TO_RADIANS
  lat3_rad, lon3_rad = lat3 * TO_RADIANS, lon3 * TO_RADIANS

  side_a = calculate_distance_to_point(lat2_rad, lon2_rad, lat3_rad, lon3_rad)
  side_b = calculate_distance_to_point(lat1_rad, lon1_rad, lat3_rad, lon3_rad)
  side_c = calculate_distance_to_point(lat1_rad, lon1_rad, lat2_rad, lon2_rad)

  s = (side_a + side_b + side_c) / 2

  area_squared = s * (s - side_a) * (s - side_b) * (s - side_c)
  if area_squared <= 0:
    return 0

  area = math.sqrt(area_squared)

  radius = (side_a * side_b * side_c) / (4 * area)
  if radius == 0:
    return 0

  curvature = 1 / radius
  return curvature

class MapTurnSpeedController:
  def get_map_curvature(self, gps_position, v_ego):
    if not gps_position:
      return 1e-6
    current_latitude = gps_position["latitude"]
    current_longitude = gps_position["longitude"]

    points = [(point["latitude"], point["longitude"]) for point in
              json.loads(params_memory.get("MapTargetVelocities") or "[]")]
    closest_idx = None
    closest_distance = 1000.0
    for i, (latitude, longitude) in enumerate(points):
      distance = calculate_distance_to_point(current_latitude * TO_RADIANS, current_longitude * TO_RADIANS,
                                             latitude * TO_RADIANS, longitude * TO_RADIANS)
      if distance < closest_distance:
        closest_distance = distance
        closest_idx = i

    if closest_idx is None:
      return 1e-6

    lookahead = PLANNER_TIME * v_ego
    distance_ahead = 0.0
    for i in range(closest_idx + 1, len(points) - 1):
      lat1, lon1 = points[i - 1]
      lat2, lon2 = points[i]
      distance_ahead += calculate_distance_to_point(lat1 * TO_RADIANS, lon1 * TO_RADIANS,
                                                    lat2 * TO_RADIANS, lon2 * TO_RADIANS)
      if distance_ahead >= lookahead:
        return max(calculate_curvature(points[i - 1], points[i], points[i + 1]), 1e-6)

    return 1e-6
