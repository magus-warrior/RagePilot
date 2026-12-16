"""Camry parallel markings and Aggressive traffic after speed matching."""
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.frogpilot.tests.test_camry_approach_centering import radar_tick
from openpilot.selfdrive.frogpilot.tests.test_camry_traffic_pickup import traffic_inputs
from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import model
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery


def parallel_lane(side, width):
  m = model(offset=.21*side, path_bias=-.17*side)
  for i, sign in ((1, -1), (2, 1)):
    m.laneLines[i].y = [v + sign*(width-3.3)*.5 for v in m.laneLines[i].y]
  return m


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['paired', 'blind', 'stale', 'fault', 'signal', 'override', 'weak', 'wide', 'shape',
                                  'crossing', 'steep', 'large', 'long', 'late', 'inexact', 'turn'])
def test_parallel_markings_keep_only_visual_history(side, case):
  r = ModelPathRecovery()
  m = parallel_lane(side, 4.05 if case == 'wide' else 3.72)
  for i in range(101):
    error = 24 if i == (94 if case == 'late' else 80) else 0
    if case == 'large' and i == 80: error = 60
    if case == 'long' and 80 <= i <= 85: error = 24
    if case == 'inexact' and 87 <= i <= 100: error = 1
    if case == 'weak': m.laneLineProbs[1] = .84
    if case == 'shape': m.laneLineStds[2] = .22
    if case == 'steep': m.laneLines[2].y[4] = m.laneLines[2].y[0] + .12
    if case == 'crossing' and i == 80: m.position.y[2] += .35*side
    if case == 'turn' and i == 80: m.meta.turnDirection = 'left'
    kwargs = {'model_time': 9.} if case == 'stale' and i == 83 else {}
    value = paired_step(r, m, i, error=error, override=case == 'override' and i == 83,
                        clearance_allowed=not (case == 'blind' and i == 83), valid=not (case == 'fault' and i == 83),
                        blinker=case == 'signal' and i == 83, **kwargs)
    if i < 100 or case != 'paired':
      assert value == 0.
    else:
      assert 0. < side * value * 15**2 <= .000451
      assert r.status['two_line_request_ticks'] == 1
      assert paired_step(r, m, 101, blocked=True) == 0.
    assert r.status['wide_lane_side'] is None and r.status['wide_lane_request_ticks'] == 0


@pytest.mark.parametrize('case', ['paired', 'standard', 'relaxed', 'switch', 'radar', 'braking', 'strong', 'close',
                                  'closing', 'model', 'signal', 'pedal', 'stop', 'repeat', 'no_surplus'])
def test_traffic_matched_release_needs_spare_distance_and_agreement(tmp_path, case):
  p, sm, _ = traffic_inputs(tmp_path, speed=7., gap=16., relative=.55, accel=-.85)
  p.a_desired = -.70
  action, radar = sm['modelV2'].action, sm['radarState']
  action.desiredAcceleration = -.25
  radar_tick(p, sm, 0)
  assert p.traffic_preview == (0., 0.)
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'switch': radar.leadOne.radarTrackId += 1
  if case == 'radar': radar.leadTwo.radar = False
  if case == 'braking': radar.leadOne.aLeadK = radar.leadTwo.aLeadK = -.65
  if case == 'strong': p.a_desired = -2.
  if case == 'close': radar.leadTwo.dRel = 12.
  if case == 'closing': radar.leadOne.vRel = radar.leadTwo.vRel = -.6
  if case == 'model': action.desiredAcceleration = -.60
  if case == 'signal': sm['carState'].leftBlinker = True
  if case == 'pedal': sm['carState'].gasPressed = True
  if case == 'stop': action.shouldStop = True
  if case == 'no_surplus': radar.leadOne.dRel = radar.leadTwo.dRel = 13.
  assert radar_tick(p, sm, int(case != 'repeat')) == (0., 0.)
  assert (p.traffic_preview[1] > 0.) == (case == 'paired')


@pytest.mark.parametrize('speed', [11.5, 12., 12.5, 13., 13.5])
def test_traffic_allowance_accounts_for_existing_road_discount(tmp_path, speed):
  p, sm, _ = traffic_inputs(tmp_path, speed=speed, gap=speed+10.)
  sm['modelV2'].action.desiredAcceleration = .25
  for i in range(35):
    offset, _ = radar_tick(p, sm, i)
  moving = lp.MAX_MOVING_COMFORT_REDUCTION * max(0., (speed-12.) / 8.)
  assert 0. < offset <= lp.STOP_DISTANCE - lp.TRAFFIC_MOVING_BUFFER - moving
  assert sm['frogpilotPlan'].tFollow == 1.
  sm['modelV2'].action.desiredAcceleration = -.1
  assert radar_tick(p, sm, 35) == (0., 0.)
