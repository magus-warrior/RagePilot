from types import SimpleNamespace

import numpy as np
import pytest

from cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib import longitudinal_planner
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import (
  LEAD_ACCEL_TAU, MAX_MOVING_COMFORT_REDUCTION, STOP_DISTANCE, aggressive_surplus_reduction,
)
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.frogpilot.tests.test_starpilot_planner import Publisher, planner_setup


pytestmark = pytest.mark.usefixtures('stock_closing_reference')


@pytest.fixture
def stock_closing_reference(monkeypatch):
  """These cases pin the earlier allowances on their own. test_aggressive_closing_law.py covers the closing law."""
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.longitudinal_planner.closing_brake_at', lambda speed: 2.5)


def highway_case(tmp_path, personality='aggressive', headway=1.):
  fixture, sm, toggles = planner_setup(tmp_path)
  p = LongitudinalPlanner(fixture.core.CP.original, init_v=28.)
  sm.logMonoTime = {'modelV2': 1_000_000_000, 'radarState': 950_000_000}
  cs, cc, controls, fp = (sm[s] for s in ('carState', 'carControl', 'controlsState', 'frogpilotPlan'))
  cs.vEgo = 28.
  cc.longActive = True
  controls.personality = personality
  controls.vCruise = 115.2
  fp.vCruise, fp.tFollow = 32., headway
  fp.minAcceleration, fp.maxAcceleration = -2.4, 1.2
  model = sm['modelV2']
  model.meta.disengagePredictions.gasPressProbs = [1.] * 6
  lead = sm['radarState'].leadOne
  lead.status = lead.radar = True
  lead.radarTrackId = 12
  lead.modelProb, lead.aLeadTau = 1., 1.5
  lead.dRel, lead.vLead = 28. * headway + 6., 28.
  return p, sm, toggles


def test_moving_gap_changes_comfort_reference_only(tmp_path):
  candidate, sm, toggles = highway_case(tmp_path)
  baseline, base_sm, base_toggles = highway_case(tmp_path)
  base_sm['carControl'].longActive = False
  candidate.update(False, sm, toggles)
  baseline.update(False, base_sm, base_toggles)
  assert candidate.mpc.yref[0, 0] == pytest.approx(-MAX_MOVING_COMFORT_REDUCTION / 38.)
  assert baseline.mpc.yref[0, 0] == 0.
  np.testing.assert_array_equal(candidate.mpc.params, baseline.mpc.params)


def test_experimental_publish_converts_the_selected_numpy_acceleration(tmp_path, monkeypatch):
  p, sm, toggles = highway_case(tmp_path)
  sm['controlsState'].experimentalMode = True
  sm['modelV2'].action.desiredAcceleration = 0.
  toggles.ragepilot_modern_longitudinal = False
  monkeypatch.setattr(longitudinal_planner, 'get_accel_from_plan',
                      lambda *args, **kwargs: (np.float64(-.44656746), np.bool_(False)))
  p.update(False, sm, toggles)
  pm = Publisher()
  p.publish(False, False, sm, pm, toggles)
  assert pm.message.valid
  assert pm.message.longitudinalPlan.aTarget == pytest.approx(-.44656746)
  assert not pm.message.longitudinalPlan.shouldStop


@pytest.mark.parametrize('personality,headway', [('aggressive', 1.), ('standard', 1.25), ('relaxed', 1.75)])
def test_steady_highway_gap_tracks_the_configured_personality(tmp_path, personality, headway):
  p, sm, toggles = highway_case(tmp_path, personality, headway)
  lead, cs = sm['radarState'].leadOne, sm['carState']
  pm = Publisher()
  for _ in range(680):
    p.update(False, sm, toggles)
    p.publish(False, False, sm, pm, toggles)
    assert p.mpc.solution_status == 0
    a = pm.message.longitudinalPlan.aTarget
    next_speed = cs.vEgo + a * .05
    lead.dRel += (lead.vLead - (cs.vEgo + next_speed) / 2.) * .05
    cs.vEgo, cs.aEgo = next_speed, a
  assert cs.vEgo == pytest.approx(28., abs=.2)
  assert lead.dRel == pytest.approx(headway * 28. + STOP_DISTANCE - MAX_MOVING_COMFORT_REDUCTION, abs=1.1)


@pytest.mark.parametrize('lead_decel,required_gap', [(2.2, 4.), (3.5, 2.)])
def test_profile_gap_yields_to_a_braking_lead_from_highway_speed(tmp_path, lead_decel, required_gap):
  p, sm, toggles = highway_case(tmp_path)
  lead, cs = sm['radarState'].leadOne, sm['carState']
  lead.dRel -= MAX_MOVING_COMFORT_REDUCTION
  pm = Publisher()
  minimum_gap = lead.dRel
  # radard decays the acceleration time constant while observing sustained braking.
  tau = FirstOrderFilter(LEAD_ACCEL_TAU, .45, .05)
  for frame in range(450):
    lead.aLeadK = -lead_decel if frame >= 25 and lead.vLead > 0. else 0.
    if lead.aLeadK < 0.:
      tau.update(0.)
    else:
      tau.x = LEAD_ACCEL_TAU
    lead.aLeadTau = float(tau.x)
    p.update(False, sm, toggles)
    p.publish(False, False, sm, pm, toggles)
    assert p.mpc.solution_status == 0
    if lead.aLeadK < 0.:
      np.testing.assert_array_equal(p.mpc.yref[:, 0], 0.)
    plan = pm.message.longitudinalPlan
    a = min(-.5, plan.aTarget) if plan.shouldStop else plan.aTarget
    next_ego = max(0., cs.vEgo + a * .05)
    next_lead = max(0., lead.vLead + lead.aLeadK * .05)
    lead.dRel += (lead.vLead + next_lead - cs.vEgo - next_ego) * .025
    minimum_gap = min(minimum_gap, lead.dRel)
    lead.vLead, cs.vEgo, cs.aEgo = next_lead, next_ego, a
  assert minimum_gap > required_gap
  assert cs.vEgo < .3


@pytest.mark.parametrize('block', ['stationary', 'lead_brake', 'closing', 'pulling_away', 'inside_gap', 'unmatched', 'off_lane',
                                    'no_radar', 'force_decel', 'stop_sign', 'experimental', 'invalid_radar', 'old_radar', 'crawl'])
def test_moving_gap_restores_the_full_reference_on_approach_or_stop(tmp_path, block):
  p, sm, toggles = highway_case(tmp_path)
  p.update(False, sm, toggles)
  assert p.mpc.yref[0, 0] < 0.
  lead = sm['radarState'].leadOne
  if block == 'stationary':
    lead.vLead = 0.
  elif block == 'lead_brake':
    lead.aLeadK = -1.2
  elif block == 'closing':
    lead.vLead = 25.
  elif block == 'pulling_away':
    lead.vLead = 31.
  elif block == 'inside_gap':
    lead.dRel = 24.
  elif block == 'unmatched':
    lead.modelProb = 0.
  elif block == 'off_lane':
    lead.yRel = 1.2
  elif block == 'no_radar':
    lead.radar = False
  elif block == 'force_decel':
    sm['controlsState'].forceDecel = True
  elif block == 'stop_sign':
    sm['frogpilotPlan'].stopSignConfirmed = True
  elif block == 'experimental':
    sm['controlsState'].experimentalMode = True
  elif block == 'invalid_radar':
    sm.valid = {**sm.valid, 'radarState': False}
  elif block == 'old_radar':
    sm.logMonoTime['radarState'] -= 250_000_000
  elif block == 'crawl':
    lead.vLead = sm['carState'].vEgo = 1.5
  p.update(False, sm, toggles)
  np.testing.assert_array_equal(p.mpc.yref[:, 0], 0.)


def closing_case(tmp_path):
  fixture, sm, flags = highway_case(tmp_path)
  cs, controls, fp = (sm[s] for s in ('carState', 'controlsState', 'frogpilotPlan'))
  cs.vEgo = cs.vEgoCluster = 30.94827
  cs.gearShifter, cs.canValid = 'drive', True
  controls.vCruise, fp.vCruise = 133., 133. / 3.6
  sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000)
  lead = sm['radarState'].leadOne
  lead.vLead, lead.vRel, lead.dRel = 27.95025, -3., 75.75
  lead.aLeadK, lead.modelProb, lead.yRel = .03985, .9789, -.44
  sm['modelV2'].action.desiredAcceleration = -.00289
  return LongitudinalPlanner(fixture.CP, init_v=cs.vEgo), sm, flags


@pytest.mark.parametrize('case,expected', [('clear', 70), ('standard', 72), ('relaxed', 72), ('inactive_lead', 0),
                                           ('braking', 72), ('no_radar', 72), ('experimental', 72), ('other_car', 70)])
def test_camry_displayed_moving_distance(tmp_path, case, expected):
  from openpilot.selfdrive.frogpilot.tests.test_traffic_mode_blend import TestTrafficModeBlend
  from openpilot.selfdrive.frogpilot.ragepilot import RAGEPILOT_FINGERPRINT

  _, sm, _ = closing_case(tmp_path)
  fixture = TestTrafficModeBlend()
  fixture.setUp()
  f, flags = fixture.following, fixture.toggles
  flags.custom_personalities, flags.human_following, flags.conditional_slower_lead = True, True, False
  flags.car_model = 'other' if case == 'other_car' else RAGEPILOT_FINGERPRINT
  lead, controls = sm['radarState'].leadOne, sm['controlsState']
  f.frogpilot_planner.lead_one, f.frogpilot_planner.tracking_lead = lead, True
  if case in ('standard', 'relaxed'):
    controls.personality = case
  elif case == 'inactive_lead':
    lead.status, lead.vLead = False, 0.
  elif case == 'braking':
    lead.aLeadK = -1.
  elif case == 'no_radar':
    lead.radar = False
  elif case == 'experimental':
    controls.experimentalMode = True
  elif case == 'other_car':
    flags.human_following = False
  f.update(0., controls, fixture.car_state, lead.dRel, sm['carState'].vEgo, flags)
  assert f.t_follow == 1.
  assert f.desired_follow_distance == expected


@pytest.mark.parametrize('case', ['clear', 'standard', 'relaxed', 'weak', 'mismatch', 'braking', 'near', 'stale', 'radar_error',
                                  'brake_pedal', 'signal', 'stop', 'traffic', 'override', 'unmatched'])
def test_camry_closing_keeps_stopping_differential_and_cruise_nodes(tmp_path, case):
  p, sm, flags = closing_case(tmp_path)
  baseline, base_sm, base_flags = closing_case(tmp_path)
  cs, lead = sm['carState'], sm['radarState'].leadOne
  if case in ('standard', 'relaxed'):
    sm['controlsState'].personality = case
  elif case == 'weak':
    lead.modelProb = .90
  elif case == 'mismatch':
    lead.vRel = 0.
  elif case == 'braking':
    lead.aLeadK = -1.
  elif case == 'near':
    lead.dRel = 72.
  elif case == 'stale':
    sm.logMonoTime['radarState'] -= 150_000_000
  elif case == 'radar_error':
    sm['radarState'].radarErrors = ['fault']
  elif case == 'brake_pedal':
    cs.brakePressed = True
  elif case == 'signal':
    cs.leftBlinker = True
  elif case == 'stop':
    sm['modelV2'].action.shouldStop = True
  elif case == 'traffic':
    sm['frogpilotCarState'].trafficMode = True
    sm['frogpilotPlan'].trafficModeBlend = 1.
  elif case == 'override':
    cs.gasPressed = True
  elif case == 'unmatched':
    lead.radar = False
  p.update(False, sm, flags)
  assert p.mpc.solution_status == 0
  offset = -p.mpc.yref[:, 0] * (p.mpc.x0[1] + 10.)
  if case == 'clear':
    base_sm['controlsState'].personality = 'standard'
    baseline.update(False, base_sm, base_flags)
    np.testing.assert_array_equal(p.mpc.params, baseline.mpc.params)
    assert STOP_DISTANCE == 6.
    assert offset[0] == 0.
    assert max(offset) == pytest.approx(2.)
    assert np.all(np.isclose(offset, 0.) | np.isclose(offset, 2.))
  else:
    np.testing.assert_array_equal(offset, 0.)


@pytest.mark.parametrize('case', ['verified', 'new_track', 'stale', 'no_model_braking', 'no_radar_braking', 'brake_pedal',
                                  'standard', 'relaxed', 'second_lead', 'no_speed_drop'])
def test_hard_braking_across_traffic_transition_requires_confirmation(tmp_path, monkeypatch, case):
  fixture, sm, flags = closing_case(tmp_path)
  planner = LongitudinalPlanner(fixture.CP, init_v=15.)
  cs, lead = sm['carState'], sm['radarState'].leadOne
  cs.vEgo = cs.vEgoCluster = 15.
  lead.dRel, lead.yRel, lead.aLeadK, lead.vLead, lead.vRel = 20., 0., -4., 14.5, -.5
  model = sm['modelV2']
  model.action.desiredAcceleration = -4.
  if case in ('standard', 'relaxed'):
    sm['controlsState'].personality = case
  clock = SimpleNamespace(monotonic_ns=lambda: 1_060_000_000)
  monkeypatch.setattr(longitudinal_planner, 'time', clock)
  planner.update(False, sm, flags)
  assert planner.mpc.solution_status == 0
  assert planner.mpc.params[0, 3] == 0.
  sm.logMonoTime = dict.fromkeys(sm, 1_050_000_000)
  if case == 'new_track':
    lead.radarTrackId += 1
  elif case == 'stale':
    sm.logMonoTime['radarState'] -= 250_000_000
  elif case == 'no_model_braking':
    model.action.desiredAcceleration = 0.
  elif case == 'no_radar_braking':
    lead.aLeadK = 0.
  elif case == 'brake_pedal':
    cs.brakePressed = True
  elif case == 'second_lead':
    sm['radarState'].leadTwo = lead
    sm['radarState'].leadTwo.radarTrackId += 1
  if case != 'no_speed_drop':
    lead.vLead, lead.vRel = 14.3, -.7
  planner.a_desired = -.8
  planner.mpc.prev_a[:] = -.8
  planner.update(False, sm, flags)
  assert planner.mpc.solution_status == 0
  if case == 'verified':
    assert planner.mpc.params[-1, 3] < -1.5
  else:
    assert planner.mpc.params[-1, 3] >= -1.1 - 1e-6


@pytest.mark.parametrize('speed,expected', [(15., 0.), (20., 0.), (21., 1.), (22., 2.), (30., 2.)])
def test_aggressive_surplus_preserves_rolling_approach(speed, expected):
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=12, modelProb=1., yRel=0., dRel=80., vLead=speed,
                         vRel=-1., aLeadK=0.)
  assert aggressive_surplus_reduction(lead, speed + 1., 1.) == pytest.approx(expected)


@pytest.mark.parametrize('case', ['matched', 'edge', 'closing', 'braking', 'weak', 'short', 'no_second', 'conflicting',
                                  'traffic', 'blend', 'standard', 'relaxed', 'other_setting', 'signal', 'brake', 'gas',
                                  'coast', 'driver', 'stale', 'radar_error', 'curve', 'model_brake', 'slow', 'fast'])
def test_aggressive_normal_city_spacing_only_changes_lead_cost(tmp_path, monkeypatch, case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_traffic_pickup import traffic_inputs

  speed = {'slow': 12., 'fast': 18., 'edge': 13.}.get(case, 14.32)
  p, sm, flags = traffic_inputs(tmp_path, speed=speed, gap=speed+6.5)
  fp, fc, cs, ct, radar, model = (sm[k] for k in ('frogpilotPlan', 'frogpilotCarState', 'carState', 'controlsState', 'radarState', 'modelV2'))
  fc.trafficMode, fp.trafficModeBlend = case == 'traffic', .1 if case == 'blend' else 0.
  cs.vEgoCluster = speed
  if case in ('standard', 'relaxed'): ct.personality = case
  if case == 'other_setting': fp.tFollow = 1.25
  if case == 'braking': radar.leadTwo.aLeadK = -.2
  if case == 'closing': radar.leadTwo.vRel, radar.leadTwo.vLead = -.4, speed-.4
  if case == 'weak': radar.leadTwo.modelProb = .90
  if case == 'short': radar.leadOne.dRel = speed+3.9
  if case == 'no_second': radar.leadTwo.status = False
  if case == 'conflicting': radar.leadTwo.vRel = .4
  if case == 'signal': cs.leftBlinker = True
  if case == 'brake': cs.brakePressed = True
  if case == 'gas': cs.gasPressed = True
  if case == 'coast': fc.forceCoast = True
  if case == 'driver': cs.steeringPressed = True
  if case == 'radar_error': radar.radarErrors = ['fault']
  if case == 'curve': model.action.desiredCurvature = .003
  if case == 'model_brake': model.action.desiredAcceleration = -.5
  sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000)
  if case == 'stale': sm.logMonoTime['carState'] -= 100_000_000
  monkeypatch.setattr(longitudinal_planner, 'time', SimpleNamespace(monotonic_ns=lambda: 1_005_000_000))
  reference = LongitudinalPlanner(p.CP, init_v=speed)
  p.update(False, sm, flags)
  monkeypatch.setattr(longitudinal_planner, 'matched_city_allowance', lambda *args: 0., raising=False)
  reference.update(False, sm, flags)
  assert p.mpc.solution_status == reference.mpc.solution_status == 0
  np.testing.assert_array_equal(p.mpc.params, reference.mpc.params)
  delta = (reference.mpc.yref[:, 0] - p.mpc.yref[:, 0]) * (speed + 10.)
  if case in ('matched', 'edge'):
    extra = .25 if case == 'edge' else .5
    assert max(delta) == pytest.approx(extra, abs=1e-5)
    assert delta[0] == 0.
    assert np.all(np.isclose(delta, 0.) | np.isclose(delta, extra))
  else:
    np.testing.assert_array_equal(p.mpc.yref, reference.mpc.yref)
    np.testing.assert_array_equal(p.mpc.a_solution, reference.mpc.a_solution)


@pytest.mark.parametrize('change,expected', [
  ({}, .5), ({'dRel': 20.25}, .25), ({'dRel': 20.}, 0.), ({'dRel': 19.99}, 0.),
  ({'vRel': -.15, 'vLead': 13.85}, 0.), ({'aLeadK': -.075}, .25),
  ({'vRel': .75, 'vLead': 14.75}, 0.), ({'vRel': float('nan')}, 0.),
  ({'radar': False}, 0.), ({'modelProb': .94}, 0.), ({'radarTrackId': -1}, 0.),
  ({'dRel': float('nan')}, 0.), ({'yRel': 1.1}, 0.),
])
def test_city_allowance_counts_only_surplus_beyond_full_stopping_distance(change, expected):
  values = dict(status=True, radar=True, radarTrackId=42, modelProb=.99, yRel=0., dRel=20.5, vLead=14., vRel=0., aLeadK=0.)
  for leads in [(SimpleNamespace(**values), SimpleNamespace(**{**values, **change})),
                (SimpleNamespace(**{**values, **change}), SimpleNamespace(**values))]:
    assert longitudinal_planner.matched_city_allowance(leads, 14., 0.) == pytest.approx(expected)
    assert longitudinal_planner.matched_city_allowance(leads, 14., float('nan')) == 0.
