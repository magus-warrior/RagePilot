"""Resolve the same cruise target for published speed and acceleration limits."""
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from openpilot.selfdrive.controls.lib.longitudinal_planner import A_CRUISE_MIN
from openpilot.selfdrive.frogpilot.controls import frogpilot_planner as planner
from openpilot.selfdrive.frogpilot.controls.lib.frogpilot_acceleration import FrogPilotAcceleration


@pytest.mark.parametrize('target,expected', [(20., 0.), (0., 0.), (21., .5), (30., 1.)])
@pytest.mark.parametrize('enabled', [False, True])
def test_acceleration_taper_uses_effective_speed_in_current_frame(monkeypatch, target, expected, enabled):
  # Keep the real planner ordering and profile computation. Stub unrelated
  # services to avoid subscriptions, parameter writes and navigation logs.
  p = planner.FrogPilotPlanner.__new__(planner.FrogPilotPlanner)
  p.v_cruise = 30. if target <= 20. else 20.
  p.last_update_monotonic = None
  p.frogpilot_following = NS(following_lead=False, traffic_mode_blend=0., update=Mock())
  p.frogpilot_acceleration = FrogPilotAcceleration(p)
  p.frogpilot_vcruise = NS(forcing_stop=False, update=Mock(return_value=target))
  p.starpilot_controls, p.auto_traffic_mode, p.frogpilot_events = Mock(), Mock(), Mock()
  p.update_navigation_trial, p.publish_navigation_status, p.set_lead_status = Mock(), Mock(), Mock(return_value=False)
  monkeypatch.setattr(planner, 'response_enabled', lambda toggles: True)
  flags = NS(acceleration_profile=2, deceleration_profile=0, map_acceleration=False, map_deceleration=False,
             human_acceleration=True, ragepilot_responsive_takeoff=True, adjacent_paths=False, adjacent_path_metrics=False,
             blind_spot_path=False, lane_detection=False, pause_lateral_below_speed=0., pause_lateral_below_signal=False)
  car = NS(vEgo=20., aEgo=0., leftBlinker=False, rightBlinker=False, standstill=False)
  fp_car = NS(ecoGear=False, sportGear=False, forceCoast=False)
  model = NS(position=NS(x=[150.]), orientationRate=NS(z=[0.]), velocity=NS(x=[20.]))
  radar = NS(leadOne=NS(status=False, dRel=0., vLead=0.))
  p.update(car, NS(enabled=enabled, vCruise=108.), fp_car, None, NS(status=None, gpsOK=False), model, False, radar, flags)
  assert p.v_cruise == target
  assert p.frogpilot_acceleration.max_accel == pytest.approx(expected if enabled else 0.)
  assert p.frogpilot_acceleration.min_accel == (A_CRUISE_MIN if enabled else 0.)
