from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.frogpilot.controls.lib.frogpilot_following import FrogPilotFollowing, camry_traffic_follow
from openpilot.selfdrive.frogpilot.toadpilot import TOADPILOT_FINGERPRINT


@pytest.mark.parametrize('speed,expected', [(0., .5), (2., .5), (4., .75), (6., 1.), (6.64, 1.), (13., 1.)])
def test_headway_returns_to_selected_profile_in_moving_traffic(speed, expected):
  assert camry_traffic_follow(speed, .5, 1.) == pytest.approx(expected)
  assert camry_traffic_follow(speed, 1.6, 1.) == 1.6


@pytest.mark.parametrize('camry', [False, True])
def test_lead_departure_preserves_camry_headway(camry):
  following = FrogPilotFollowing(NS())
  following.t_follow = .55
  flags = NS(car_model=TOADPILOT_FINGERPRINT if camry else 'other', human_following=True, conditional_slower_lead=True)
  following.update_follow_values(10., 2., 4.5, flags)
  if camry:
    assert following.t_follow == .55
  else:
    assert following.t_follow < .55


def test_traffic_blend_preserves_preference_and_does_not_change_other_cars():
  from openpilot.selfdrive.frogpilot.tests.test_traffic_mode_blend import TestTrafficModeBlend
  fixture = TestTrafficModeBlend()
  fixture.setUp()
  flags = fixture.toggles
  flags.traffic_mode_follow = [.5, .5]
  flags.custom_personalities = True
  flags.car_model = TOADPILOT_FINGERPRINT
  fixture.car_state.trafficMode = True
  fixture.following.traffic_mode_blend = 1.
  def update():
    fixture.following.update(0., fixture.controls_state, fixture.car_state, 12., 6.64, flags)
    return fixture.following.t_follow
  assert update() == pytest.approx(1.)
  flags.car_model = 'other'
  assert update() == pytest.approx(.5)
