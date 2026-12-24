"""Traffic headway reaches the solver without another approach allowance."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.frogpilot.tests.test_starpilot_planner import planner_setup
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.toad_modeld.starpilot_long.mpc import LEAD_DANGER_FACTOR, get_stopped_equivalence_factor


@pytest.mark.parametrize('radar', [False, True])
def test_traffic_entry_clears_extra_approach_headway(tmp_path, radar):
  planner, _, _ = planner_setup(tmp_path)
  core = planner.core
  lead = NS(status=True, radar=radar, modelProb=1., dRel=16., vLead=8., aLeadK=-.3)
  for _ in range(30):
    normal = core.get_dynamic_t_follow(.7, lead, 10.)
  assert normal > .75
  # Do not carry extra normal-mode headway into the selected traffic gap.
  assert core.get_dynamic_t_follow(.7, lead, 10., 1.) == pytest.approx(.7)
  # Full traffic follows changes to the supplied profile immediately.
  assert core.get_dynamic_t_follow(.8, lead, 10., 1.) == pytest.approx(.8)


def test_traffic_transition_gradually_removes_approach_allowance(tmp_path):
  planner, _, _ = planner_setup(tmp_path)
  lead = NS(status=True, radar=True, modelProb=1., dRel=16., vLead=8., aLeadK=-.3)
  results = []
  for blend in (0., .5, 1.):
    planner.core.effective_t_follow = None
    for _ in range(30):
      value = planner.core.get_dynamic_t_follow(.7, lead, 10., blend)
    results.append(value)
  assert results[0] > results[1] > results[2]
  assert results[1] - .7 == pytest.approx((results[0] - .7) / 2.)


def approaching_lead(tmp_path, blend, speed=10., lead_speed=8., gap=16., lead_accel=-.3):
  planner, sm, toggles = planner_setup(tmp_path)
  planner.core.v_desired_filter.x = speed
  sm['carState'].vEgo = sm['carState'].vEgoCluster = speed
  plan = sm['frogpilotPlan']
  plan.tFollow, plan.trafficModeBlend = .7, blend
  plan.accelerationJerk, plan.speedJerk = 100., 2.5
  sm['frogpilotCarState'].trafficMode = blend > 0.
  model = sm['modelV2']
  model.position.x = (np.asarray(ModelConstants.T_IDXS) * speed).tolist()
  model.velocity.x = [speed] * 33
  model.action.desiredAcceleration = .4
  model.action.shouldStop = False
  model.meta.disengagePredictions.gasPressProbs = [1.] * 6
  for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    lead.status = lead.radar = True
    lead.dRel, lead.vLead, lead.vLeadK, lead.aLeadK = gap, lead_speed, lead_speed, lead_accel
    lead.modelProb, lead.aLeadTau = 1., 1.5
  return planner, sm, toggles


@pytest.mark.parametrize('blend', [0., .5, 1.])
def test_solver_uses_selected_traffic_headway(tmp_path, blend):
  planner, sm, toggles = approaching_lead(tmp_path, blend)
  for _ in range(35):
    planner.update(False, sm, toggles)
  assert planner.mpc.solution_status == 0
  # At full traffic the actual optimization receives the profile's headway,
  # including when an approaching lead would add spacing in normal mode.
  if blend == 1.:
    np.testing.assert_allclose(planner.mpc.params[:, 4], .7, rtol=0., atol=1e-7)
  else:
    assert planner.mpc.params[0, 4] > .7 + .02
  assert np.isfinite(planner.output_a_target)


def test_traffic_avoids_extra_braking_at_same_lead_gap(tmp_path):
  targets = []
  for blend in (0., 1.):
    planner, sm, toggles = approaching_lead(tmp_path, blend, speed=12., lead_speed=11., gap=20., lead_accel=0.)
    for _ in range(60):
      planner.update(False, sm, toggles)
    assert planner.mpc.solution_status == 0
    targets.append(planner.output_a_target)
  # Both respond to the closing lead. Traffic does not brake as strongly
  # just to create the separate normal-mode approach allowance.
  assert targets[0] < targets[1] < 0.
  assert targets[1] - targets[0] > .01


def test_traffic_shortens_the_rolling_gap_through_the_solver_cost(tmp_path):
  targets = []
  for blend in (0., 1.):
    planner, sm, toggles = approaching_lead(tmp_path, blend=blend, speed=.9, lead_speed=1.2, gap=5.7, lead_accel=0.)
    sm['carControl'].longActive = True
    for _ in range(35):
      planner.update(False, sm, toggles)
    mpc = planner.mpc
    targets.append(planner.output_a_target)
    expected_obstacle = mpc.lead_xv_0[0, 0] + get_stopped_equivalence_factor(mpc.lead_xv_0[0, 1])
    assert mpc.params[0, 2] == pytest.approx(expected_obstacle)
    assert mpc.params[0, 5] == LEAD_DANGER_FACTOR
    if blend:
      assert mpc.yref[0, 0] < 0.
    else:
      assert mpc.yref[0, 0] == 0.
  assert targets[1] > targets[0] + .01


@pytest.mark.parametrize('block', ['braking lead', 'unmatched lead', 'stationary lead', 'stop sign', 'higher speed'])
def test_traffic_rolling_gap_reference_stays_off_outside_confirmed_creep(tmp_path, block):
  speed = 5. if block == 'higher speed' else 1.
  lead_speed = 0. if block == 'stationary lead' else speed + .1
  lead_accel = -.55 if block == 'braking lead' else 0.
  planner, sm, toggles = approaching_lead(tmp_path, blend=1., speed=speed, lead_speed=lead_speed, gap=6., lead_accel=lead_accel)
  sm['carControl'].longActive = True
  if block == 'stop sign':
    sm['frogpilotPlan'].stopSignConfirmed = True
  if block == 'unmatched lead':
    sm['radarState'].leadOne.modelProb = sm['radarState'].leadTwo.modelProb = 0.
  for _ in range(35):
    planner.update(False, sm, toggles)
  np.testing.assert_array_equal(planner.mpc.yref[:, 0], 0.)


def test_traffic_rolling_gap_fades_before_a_strong_lead_brake(tmp_path):
  references = []
  for decel in (-.04, -.15, -.29, -.31):
    planner, sm, toggles = approaching_lead(tmp_path, blend=1., speed=1., lead_speed=1.4, gap=5.6, lead_accel=decel)
    sm['carControl'].longActive = True
    for _ in range(35):
      planner.update(False, sm, toggles)
    references.append(planner.mpc.yref[0, 0])
  assert references[0] < references[1] < references[2] < references[3] == 0.
  assert abs(references[2]) < .01


def traffic_creep_standstill(tmp_path):
  planner, sm, toggles = approaching_lead(tmp_path, blend=1., speed=0., lead_speed=.35, gap=4.4, lead_accel=.15)
  toggles.vEgoStopping = .25
  toggles.ragepilot_improved_stop_and_go = True
  sm['carState'].standstill = sm['carState'].canValid = True
  sm['carState'].gearShifter = 'drive'
  sm['carControl'].longActive = True
  sm['controlsState'].experimentalMode = True
  sm['controlsState'].longControlState = 'stopping'
  model = sm['modelV2']
  model.action.shouldStop = True
  model.action.desiredAcceleration = 0.
  return planner, sm, toggles


def test_traffic_creep_releases_a_slow_confirmed_lead_for_a_bounded_time(tmp_path):
  planner, sm, toggles = traffic_creep_standstill(tmp_path)
  for _ in range(4):
    planner.update(False, sm, toggles)
    assert planner.output_should_stop
  # The model still predicts a stop, while radar and vision agree that the lead is opening the gap.
  for _ in range(55):
    planner.update(False, sm, toggles)
  assert not planner.output_should_stop
  assert planner.output_a_target == pytest.approx(.50)
  for _ in range(20):
    planner.update(False, sm, toggles)
  assert planner.output_should_stop


def test_traffic_creep_follows_confirmed_lead_past_the_stationary_model_path(tmp_path):
  planner, sm, toggles = traffic_creep_standstill(tmp_path)
  for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    lead.dRel, lead.vLead, lead.vLeadK = 7., 1.3, 1.3
  assert sm['modelV2'].action.shouldStop
  for _ in range(10):
    planner.update(False, sm, toggles)
  assert not planner.output_should_stop
  assert planner.output_a_target == pytest.approx(.5)

  state = sm['carState']
  state.vEgo, state.standstill = .65, False
  sm['controlsState'].experimentalMode = False
  sm['controlsState'].longControlState = 'pid'
  for _ in range(4):
    planner.update(False, sm, toggles)
  assert not planner.output_should_stop
  assert .25 < planner.output_a_target < .5

  for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    lead.vLead = lead.vLeadK = .65
  planner.update(False, sm, toggles)
  assert planner.traffic_creep_elapsed == 0.


@pytest.mark.parametrize('interruption', ['brake', 'gas', 'hold', 'disengage', 'moving', 'red_light', 'stop_sign',
                                          'forced_stop', 'map_stop', 'force_decel', 'stopped_lead', 'closer_lead',
                                          'braking_lead', 'unmatched_lead', 'stale_radar', 'traffic_exit'])
def test_traffic_creep_cancels_with_an_interruption(tmp_path, monkeypatch, interruption):
  planner, sm, toggles = traffic_creep_standstill(tmp_path)
  for _ in range(45):
    planner.update(False, sm, toggles)
  assert planner.output_a_target == pytest.approx(.50)

  cs, cc, plan = sm['carState'], sm['carControl'], sm['frogpilotPlan']
  if interruption == 'brake':
    cs.brakePressed = True
  elif interruption == 'gas':
    cs.gasPressed = True
  elif interruption == 'hold':
    cs.brakeHoldActive = True
  elif interruption == 'disengage':
    cc.longActive = False
  elif interruption == 'moving':
    cs.vEgo, cs.standstill = .3, False
  elif interruption == 'red_light':
    plan.redLight = True
  elif interruption == 'stop_sign':
    plan.stopSignConfirmed = True
  elif interruption == 'forced_stop':
    plan.forcingStop, plan.vCruise = True, 0.
  elif interruption == 'map_stop':
    plan.mapStopActive = True
  elif interruption == 'force_decel':
    sm['controlsState'].forceDecel = True
  elif interruption == 'stopped_lead':
    for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
      lead.vLead = lead.vLeadK = 0.
  elif interruption == 'closer_lead':
    sm['radarState'].leadTwo.dRel = 3.5
  elif interruption == 'braking_lead':
    for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
      lead.aLeadK = -.3
  elif interruption == 'unmatched_lead':
    for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
      lead.modelProb = 0.
  elif interruption == 'stale_radar':
    monkeypatch.setitem(sm.valid, 'radarState', False)
  elif interruption == 'traffic_exit':
    sm['frogpilotCarState'].trafficMode = False

  planner.update(False, sm, toggles)
  assert planner.core.traffic_creep_elapsed == 0.
  assert planner.output_a_target < .50
