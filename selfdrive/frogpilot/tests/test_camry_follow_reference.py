"""Camry Aggressive with an approaching lead and the native ACC solver."""
import numpy as np
import pytest

from openpilot.selfdrive.frogpilot.tests.test_camry_freeway_following import freeway_case
from openpilot.selfdrive.frogpilot.tests.test_camry_traffic_pickup import plan, traffic_inputs


pytestmark = pytest.mark.usefixtures('stock_closing_reference')


@pytest.fixture
def stock_closing_reference(monkeypatch):
  """These cases pin the earlier allowances on their own. test_aggressive_closing_law.py covers the closing law."""
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.longitudinal_planner.closing_brake_at', lambda speed: 2.5)


def reference_distance(planner):
  return -planner.mpc.yref[:, 0] * (planner.mpc.x0[1] + 10.)


@pytest.mark.parametrize('case', ['closing', 'repeated', 'track', 'slowing', 'weak', 'conflict', 'near', 'model', 'radar', 'stale',
                                  'gas', 'brake', 'standard', 'relaxed', 'custom', 'cruise', 'inconsistent', 'curve', 'override'])
def test_closing_surplus_requires_two_fresh_observations(tmp_path, monkeypatch, case):
  p, sm, flags = freeway_case(tmp_path)
  radar = sm['radarState']
  lead = radar.leadOne
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 48., 27., -1., 0.
  radar.mdMonoTime = 950_000_000
  plan(p, sm, flags, monkeypatch, 0)
  assert max(reference_distance(p)) <= 2.00001
  if case != 'repeated': radar.mdMonoTime += 50_000_000
  if case == 'track': lead.radarTrackId += 1
  if case == 'slowing': lead.aLeadK = -.3
  if case == 'weak': lead.modelProb = .9
  if case == 'conflict':
    radar.leadTwo = lead
    radar.leadTwo.dRel = 32.
  if case == 'near': lead.dRel = 35.
  if case == 'model': sm['modelV2'].action.desiredAcceleration = -.4
  if case == 'radar': radar.radarErrors = ['fault']
  if case == 'stale': radar.mdMonoTime = 850_000_000
  if case == 'gas': sm['carState'].gasPressed = True
  if case == 'brake': sm['carState'].brakePressed = True
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'custom': sm['frogpilotPlan'].tFollow = 1.25
  if case == 'cruise': sm['frogpilotPlan'].vCruise = 28.
  if case == 'inconsistent': lead.vRel = -.1
  if case == 'curve': sm['modelV2'].action.desiredCurvature = .002
  if case == 'override': sm['carState'].steeringPressed = True
  p.mpc.prev_a[:] = 0.
  p.a_desired = 0.
  plan(p, sm, flags, monkeypatch, 1)
  distance = reference_distance(p)
  if case == 'closing':
    assert 2. < max(distance) <= 6.
    assert distance[0] == 0.  # The cruise obstacle limits the first node.
    np.testing.assert_array_equal(p.mpc.params[:, 3], 0.)
  else:
    assert max(distance) <= 2.00001
  np.testing.assert_allclose(p.mpc.params[:, 4], sm['frogpilotPlan'].tFollow)


@pytest.mark.parametrize('case', ['braking', 'flat', 'track', 'repeated', 'standard', 'relaxed', 'model_gap'])
def test_freeway_braking_counts_speed_difference_before_equal_speed_gap(tmp_path, monkeypatch, case):
  p, sm, flags = freeway_case(tmp_path)
  radar = sm['radarState']
  lead = radar.leadOne
  # 6 m beyond the equal-speed reference. The relative stopping
  # distance has already consumed that room on the second observation.
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 40., 27.5, -.5, -3.5
  radar.mdMonoTime = 950_000_000
  plan(p, sm, flags, monkeypatch, 0)
  np.testing.assert_array_equal(p.mpc.params[:, 3], 0.)
  if case != 'flat': lead.vLead, lead.vRel = 27.3, -.7
  if case != 'repeated': radar.mdMonoTime += 50_000_000
  if case == 'track': lead.radarTrackId += 1
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'model_gap': lead.vRel = 0.
  p.mpc.prev_a[:] = 0.
  plan(p, sm, flags, monkeypatch, 1)
  assert p.mpc.params[0, 3] == 0.
  if case == 'braking':
    assert min(p.mpc.params[:, 3]) < -1.
  else:
    np.testing.assert_array_equal(p.mpc.params[:, 3], 0.)


@pytest.mark.parametrize('case', ['closing', 'weak', 'stale', 'no_model', 'standard', 'relaxed', 'gas', 'brake', 'radar_error'])
def test_traffic_approach_ramps_only_with_model_and_radar_support(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=11.5, gap=24., relative=-1.5)
  radar = sm['radarState']
  radar.mdMonoTime = 950_000_000
  sm['modelV2'].action.desiredAcceleration = -.5
  for lead in (radar.leadOne, radar.leadTwo):
    lead.aLeadK = -1.6
    if case == 'weak': lead.modelProb = .9
  if case == 'no_model': sm['modelV2'].action.desiredAcceleration = 0.
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'stale': radar.mdMonoTime = 850_000_000
  if case == 'gas': sm['carState'].gasPressed = True
  if case == 'brake': sm['carState'].brakePressed = True
  if case == 'radar_error': radar.radarErrors = ['fault']
  plan(p, sm, flags, monkeypatch, 0)
  history = p.mpc.params[:, 3]
  assert history[0] == 0.
  if case == 'closing':
    assert -.5 <= min(history) < -.1
  else:
    np.testing.assert_array_equal(history, 0.)


@pytest.mark.parametrize('case', ['closing', 'steady', 'repeated', 'throttle', 'weak', 'cut', 'fault', 'flat_plan'])
def test_close_hard_braking_advances_only_a_confirmed_falling_plan(tmp_path, monkeypatch, case):
  p, sm, flags = freeway_case(tmp_path)
  radar = sm['radarState']
  lead = radar.leadOne
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 32., 26., -2., -3.5
  radar.mdMonoTime = 950_000_000
  plan(p, sm, flags, monkeypatch, 0)
  if case != 'repeated': radar.mdMonoTime += 50_000_000
  if case != 'steady': lead.vLead, lead.vRel = 25.8, -2.2
  if case == 'throttle': sm['modelV2'].action.desiredAcceleration = .5
  if case == 'weak': lead.modelProb = .8
  if case == 'cut': lead.radarTrackId += 1
  if case == 'fault': radar.radarErrors = ['fault']
  p.a_desired = -2.5
  p.mpc.prev_a[:] = -2.5 if case == 'flat_plan' else np.linspace(-2.5, -3.4, len(p.mpc.prev_a))
  before = p.mpc.prev_a.copy()
  plan(p, sm, flags, monkeypatch, 1)
  after = p.mpc.params[:, 3]
  if case == 'closing':
    assert 0. < max(before - after) <= .300001
    assert min(after) >= min(before)
    assert after[0] == before[0]
  else:
    np.testing.assert_allclose(after, before)


@pytest.mark.parametrize('follow', [1., 1.01, 1.05, 1.10, 1.25, 1.45])
def test_more_aggressive_follow_time_preserves_brake_preview(tmp_path, monkeypatch, follow):
  p, sm, flags = freeway_case(tmp_path)
  radar = sm['radarState']
  sm['frogpilotPlan'].tFollow = follow
  lead = radar.leadOne
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 40., 27.5, -.5, -3.5
  radar.mdMonoTime = 950_000_000
  plan(p, sm, flags, monkeypatch, 0)
  np.testing.assert_array_equal(p.mpc.params[:, 3], 0.)
  lead.vLead, lead.vRel = 27.3, -.7
  radar.mdMonoTime += 50_000_000
  p.mpc.prev_a[:] = 0.
  plan(p, sm, flags, monkeypatch, 1)
  assert p.mpc.params[0, 3] == 0.
  assert min(p.mpc.params[:, 3]) < -1.
  np.testing.assert_allclose(p.mpc.params[:, 4], follow)


@pytest.mark.parametrize('follow', [1.01, 1.05, 1.10, 1.25])
def test_traffic_braking_keeps_custom_follow_time(tmp_path, monkeypatch, follow):
  speed = 11.5
  p, sm, flags = traffic_inputs(tmp_path, speed=speed, gap=speed*follow + 12.5, relative=-1.5)
  sm['frogpilotPlan'].tFollow = follow
  radar = sm['radarState']
  radar.mdMonoTime = 950_000_000
  sm['modelV2'].action.desiredAcceleration = -.5
  radar.leadOne.aLeadK = radar.leadTwo.aLeadK = -1.6
  plan(p, sm, flags, monkeypatch, 0)
  assert p.mpc.params[0, 3] == 0.
  assert -.5 <= min(p.mpc.params[:, 3]) < -.1
  np.testing.assert_allclose(p.mpc.params[:, 4], follow)
