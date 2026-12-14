import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.longitudinal_planner import get_accel_from_plan
from openpilot.selfdrive.frogpilot.tests.test_frogpilot_moving_profile_gap import highway_case
from openpilot.selfdrive.frogpilot.tests.test_starpilot_planner import Publisher


def rolling_case(tmp_path, blend=1., speed=2.55):
  p, sm, toggles = highway_case(tmp_path, headway=.55)
  p.v_desired_filter.x = speed
  sm['carState'].vEgo = speed
  sm['frogpilotCarState'].trafficMode = blend > 0.
  sm['frogpilotPlan'].trafficModeBlend = blend
  lead = sm['radarState'].leadOne
  lead.dRel, lead.vLead = 6. + .55 * speed, speed
  return p, sm, toggles


def test_traffic_gap_blend_changes_the_comfort_reference_only(tmp_path):
  references, constraints = [], []
  for blend in (0., .5, 1.):
    p, sm, toggles = rolling_case(tmp_path, blend, speed=2.)
    p.update(False, sm, toggles)
    references.append(p.mpc.yref[0, 0])
    constraints.append(p.mpc.params.copy())
  assert references == pytest.approx([0., -.1, -.2])
  np.testing.assert_array_equal(constraints[0], constraints[1])
  np.testing.assert_array_equal(constraints[0], constraints[2])


@pytest.mark.parametrize('condition', ['off', 'lead_stopped', 'lead_braking', 'unmatched', 'experimental',
                                       'braking_for_stop', 'standstill', 'road_speed', 'radar_stale'])
def test_traffic_gap_reduction_stays_off_outside_rolling_follow(tmp_path, condition):
  p, sm, toggles = rolling_case(tmp_path)
  lead, fp = sm['radarState'].leadOne, sm['frogpilotPlan']
  if condition == 'off':
    fp.trafficModeBlend = 0.
  elif condition == 'lead_stopped':
    lead.vLead = 0.
  elif condition == 'lead_braking':
    lead.aLeadK = -.35
  elif condition == 'unmatched':
    lead.modelProb = 0.
  elif condition == 'experimental':
    sm['controlsState'].experimentalMode = True
  elif condition == 'braking_for_stop':
    fp.redLight = True
  elif condition == 'standstill':
    sm['carState'].vEgo = p.v_desired_filter.x = 0.
  elif condition == 'road_speed':
    sm['carState'].vEgo = p.v_desired_filter.x = lead.vLead = 4.5
  elif condition == 'radar_stale':
    sm.logMonoTime['radarState'] -= 250_000_000
  p.update(False, sm, toggles)
  np.testing.assert_array_equal(p.mpc.yref[:, 0], 0.)


def test_traffic_mode_closes_the_rolling_gap_at_the_recorded_crawl_speed(tmp_path):
  gaps = []
  for blend in (0., 1.):
    p, sm, toggles = rolling_case(tmp_path, blend)
    lead, cs = sm['radarState'].leadOne, sm['carState']
    publisher = Publisher()
    for _ in range(450):
      p.update(False, sm, toggles)
      p.publish(False, False, sm, publisher, toggles)
      assert p.mpc.solution_status == 0
      plan = publisher.message.longitudinalPlan
      assert not plan.shouldStop
      next_speed = max(0., cs.vEgo + plan.aTarget * .05)
      lead.dRel += (lead.vLead - (cs.vEgo + next_speed) / 2.) * .05
      cs.vEgo, cs.aEgo = next_speed, plan.aTarget
    assert cs.vEgo == pytest.approx(2.55, abs=.15)
    gaps.append(lead.dRel)
  assert gaps[0] == pytest.approx(7.40, abs=.3)
  assert gaps[1] == pytest.approx(5.95, abs=.4)


@pytest.mark.parametrize('condition', ['moderate', 'urgent', 'experimental', 'unmatched', 'stale', 'normal_profile',
                                       'gas', 'brake', 'opening', 'second_lead'])
def test_traffic_mode_eases_in_earlier_for_a_confirmed_braking_lead(tmp_path, condition):
  planner, sm, toggles = rolling_case(tmp_path, speed=7.8)
  lead = sm['radarState'].leadOne
  lead.dRel, lead.vLead, lead.aLeadK = 10., 7.25, -.65
  if condition == 'urgent':
    lead.dRel, lead.vLead, lead.aLeadK = 10., 4., -2.
  elif condition == 'experimental':
    sm['controlsState'].experimentalMode = True
  elif condition == 'unmatched':
    lead.modelProb = .6
  elif condition == 'stale':
    sm.logMonoTime['radarState'] -= 250_000_000
  elif condition == 'normal_profile':
    sm['frogpilotPlan'].trafficModeBlend = 0.
  elif condition == 'gas':
    sm['carState'].gasPressed = True
  elif condition == 'brake':
    sm['carState'].brakePressed = True
  elif condition == 'opening':
    lead.vLead = 9.
  elif condition == 'second_lead':
    sm['radarState'].leadTwo = lead
    lead.status = False

  publisher = Publisher()
  for _ in range(6 if condition == 'urgent' else 1):
    previous = planner.mpc.prev_a.copy()
    planner.update(False, sm, toggles)
    planner.publish(False, False, sm, publisher, toggles)
  assert planner.mpc.solution_status == 0
  plan = publisher.message.longitudinalPlan
  raw_target, _ = get_accel_from_plan(plan.speeds, plan.accels,
                                     action_t=planner.CP.longitudinalActuatorDelay + .05,
                                     vEgoStopping=toggles.vEgoStopping)
  expected_target = sm['modelV2'].action.desiredAcceleration if condition == 'experimental' else raw_target
  assert plan.aTarget == pytest.approx(expected_target, abs=1e-4)
  reference = planner.mpc.params[:, 3]
  if condition in ('moderate', 'second_lead'):
    np.testing.assert_allclose(reference, -.60, atol=1e-5)
  elif condition == 'urgent':
    assert plan.aTarget < -.95
    assert np.all(reference <= previous)
  else:
    np.testing.assert_array_equal(reference, previous)


def test_acceleration_is_continuous_across_cruise_to_lead_handoff(tmp_path):
  planner, sm, toggles = rolling_case(tmp_path, speed=4.3)
  lead, fp = sm['radarState'].leadOne, sm['frogpilotPlan']
  fp.tFollow = .6
  fp.accelerationJerk, fp.dangerJerk, fp.speedJerk = 100., 100., 2.5
  planner.a_desired = 1.
  planner.mpc.prev_a[:] = 1.
  lead.aLeadTau = 1.5
  publisher = Publisher()
  sources, targets = [], []
  for i in range(22):
    lead.dRel, lead.vLead, lead.aLeadK = 11. - .08*i, 4.3 - .055*i, -.05*i
    planner.update(False, sm, toggles)
    planner.publish(False, False, sm, publisher, toggles)
    sources.append(planner.mpc.source)
    targets.append(publisher.message.longitudinalPlan.aTarget)
  handoff = sources.index('lead0')
  assert handoff > 0 and all(source == 'cruise' for source in sources[:handoff])
  assert targets[0] > .5 and min(targets) < -.5
  assert np.min(np.diff(targets)) > -.4

@pytest.mark.parametrize('gap,first_target', [(12.29, 0.), (11.29, -.30), (10., -.60)])
def test_extra_braking_ramps_with_room_and_responds_inside_the_profile_gap(tmp_path, gap, first_target):
  planner, sm, toggles = rolling_case(tmp_path, speed=7.8)
  lead = sm['radarState'].leadOne
  lead.dRel, lead.vLead, lead.aLeadK = gap, 7.25, -.65
  planner.update(False, sm, toggles)
  reference = planner.mpc.params[:, 3]
  assert reference[0] == pytest.approx(first_target, abs=1e-4)
  assert reference[-1] == pytest.approx(-.60, abs=1e-4)
  assert np.all(np.diff(reference) <= 1e-6)

def test_swapping_slots_preserves_the_more_urgent_traffic_braking_cue(tmp_path):
  references = []
  for reverse in (False, True):
    planner, sm, toggles = rolling_case(tmp_path, speed=7.8)
    radar = sm['radarState']
    radar.leadTwo = radar.leadOne
    leads = (radar.leadTwo, radar.leadOne) if reverse else (radar.leadOne, radar.leadTwo)
    for lead, gap, decel in zip(leads, (12., 9.), (-2., -.65)):
      lead.dRel, lead.vLead, lead.aLeadK = gap, 6.7, decel
    planner.update(False, sm, toggles)
    references.append(planner.mpc.params[:, 3].copy())
  np.testing.assert_array_equal(references[0], references[1])
  assert references[0][0] == pytest.approx(-.60)
  assert references[0][-1] == pytest.approx(-.95)


def moving_radar_case(tmp_path, speed, lead_speed, gap, lead_accel, blend):
  planner, sm, toggles = rolling_case(tmp_path, blend=blend, speed=speed)
  cs = sm['carState']
  cs.gearShifter, cs.canValid, cs.standstill = 'drive', True, False
  lead = sm['radarState'].leadOne
  lead.vLead, lead.dRel, lead.aLeadK = lead_speed, gap, lead_accel
  sm['modelV2'].action.desiredAcceleration = 0.
  return planner, sm, toggles


@pytest.mark.parametrize('blend', [0., .5, 1.])
def test_radar_approach_matches_starpilot_and_recovers(tmp_path, blend):
  from openpilot.selfdrive.frogpilot.tests.test_starpilot_planner import planner_setup
  star, _, _ = planner_setup(tmp_path)
  planner, sm, toggles = moving_radar_case(tmp_path, 15., 13.5, 16., -1.2, blend)
  lead, fp = sm['radarState'].leadOne, sm['frogpilotPlan']
  for i in range(16):
    if i == 6:
      lead.vLead, lead.aLeadK = 16., .3
    previous = planner.mpc.prev_a.copy()
    planner.update(False, sm, toggles)
    expected = star.core.get_dynamic_t_follow(fp.tFollow, lead, 15., blend)
    np.testing.assert_allclose(planner.mpc.params[:, 4], expected)
    if blend == 0.:
      np.testing.assert_array_equal(planner.mpc.params[:, 3], previous)
    if i == 5 and blend < 1.:
      assert expected > fp.tFollow
  assert expected == pytest.approx(fp.tFollow)


@pytest.mark.parametrize('block', ['lost', 'confidence', 'override', 'traffic', 'stale', 'highway', 'crawl'])
def test_approach_headway_resets_outside_confirmed_follow(tmp_path, block):
  planner, sm, toggles = moving_radar_case(tmp_path, 15., 13.5, 16., -1.2, 0.)
  planner.update(False, sm, toggles)
  assert planner.approach_headway > sm['frogpilotPlan'].tFollow
  if block == 'lost':
    sm['radarState'].leadOne.status = False
  elif block == 'confidence':
    sm['radarState'].leadOne.modelProb = .5
  elif block == 'override':
    sm['carState'].brakePressed = True
  elif block == 'traffic':
    sm['frogpilotPlan'].trafficModeBlend = 1.
  elif block == 'stale':
    sm.logMonoTime['radarState'] = 1
  else:
    sm['carState'].vEgo = 25. if block == 'highway' else 6.
  planner.update(False, sm, toggles)
  assert planner.approach_headway is None
  np.testing.assert_allclose(planner.mpc.params[:, 4], sm['frogpilotPlan'].tFollow)


@pytest.mark.parametrize('block', ['none', 'cut_in', 'lead_lost', 'invalid_lead', 'closing', 'lead_braking',
                                  'inside_gap', 'stale', 'stop', 'model_brake', 'red_light', 'gas', 'brake',
                                  'hold', 'inactive', 'invalid_car', 'signal', 'creep'])
def test_rolling_brake_recovery_rechecks_all_leads_and_driver_each_frame(tmp_path, block):
  planner, sm, toggles = moving_radar_case(tmp_path, 6., 9., 14., .4, 1.)
  radar, cs, model = sm['radarState'], sm['carState'], sm['modelV2']
  planner.a_desired = -.9
  planner.mpc.prev_a[:] = -.9
  planner.update(False, sm, toggles)
  np.testing.assert_allclose(planner.mpc.params[0, 3], -.9)
  assert planner.mpc.params[-1, 3] == pytest.approx(0.)
  if block == 'cut_in':
    radar.leadTwo = radar.leadOne
    radar.leadTwo.dRel, radar.leadTwo.vLead = 5., 2.
  elif block == 'lead_lost':
    radar.leadOne.status = False
  elif block == 'invalid_lead':
    radar.leadOne.modelProb = float('nan')
  elif block == 'closing':
    radar.leadOne.vLead = cs.vEgo - .5
  elif block == 'lead_braking':
    radar.leadOne.aLeadK = -1.
  elif block == 'inside_gap':
    radar.leadOne.dRel = 6.
  elif block == 'stale':
    sm.logMonoTime['radarState'] -= 250_000_000
  elif block == 'stop':
    model.action.shouldStop = True
  elif block == 'model_brake':
    model.action.desiredAcceleration = -.8
  elif block == 'red_light':
    sm['frogpilotPlan'].redLight = True
  elif block in ('gas', 'brake', 'hold', 'signal'):
    setattr(cs, {'gas':'gasPressed', 'brake':'brakePressed', 'hold':'brakeHoldActive', 'signal':'leftBlinker'}[block], True)
  elif block == 'inactive':
    sm['carControl'].longActive = False
  elif block == 'invalid_car':
    sm.valid = {**sm.valid, 'carState': False}
  elif block == 'creep':
    cs.vEgo = 1.
  planner.a_desired = -.9
  planner.mpc.prev_a[:] = -.9
  planner.update(False, sm, toggles)
  if block == 'none':
    assert planner.mpc.params[-1, 3] == pytest.approx(0.)
  else:
    np.testing.assert_allclose(planner.mpc.params[:, 3], -.9)


@pytest.mark.parametrize('reason', ['clear', 'far', 'steady', 'unmatched', 'off_lane', 'low_confidence',
                                    'driver', 'stop', 'indicator', 'traffic', 'stale', 'stationary', 'model'])
def test_early_radar_approach_eases_only_positive_forecast(tmp_path, reason):
  p, sm, toggles = moving_radar_case(tmp_path, 20., 15., 70., -.5, 0.)
  cs, lead, fp = sm['carState'], sm['radarState'].leadOne, sm['frogpilotPlan']
  fp.tFollow = 1.
  if reason == 'far': lead.dRel = 95.
  if reason == 'steady': lead.vLead, lead.aLeadK = 20., 0.
  if reason == 'unmatched': lead.radar = False
  if reason == 'off_lane': lead.yRel = 1.1
  if reason == 'low_confidence': lead.modelProb = .94
  if reason == 'driver': cs.brakePressed = True
  if reason == 'stop': fp.redLight = True
  if reason == 'indicator': cs.leftBlinker = True
  if reason == 'traffic': fp.trafficModeBlend = 1.
  if reason == 'stale': sm.logMonoTime['radarState'] -= 250_000_000
  if reason == 'stationary': lead.vLead, lead.dRel = 0., 120.
  if reason == 'model': sm['modelV2'].action.shouldStop = True
  p.a_desired = .6
  prev = np.linspace(.6, -.3, len(p.mpc.prev_a))
  p.mpc.prev_a[:] = prev
  p.update(False, sm, toggles)
  assert p.mpc.solution_status == 0
  if reason == 'clear':
    assert 1. < p.approach_headway <= 1.05
    ref = p.mpc.params[:, 3]
    assert ref[0] == prev[0] and np.any(ref < prev)
    np.testing.assert_array_equal(ref[prev <= 0.], prev[prev <= 0.])
    assert np.all(ref[prev > 0.] >= .70 * prev[prev > 0.])
  else:
    assert p.approach_headway is None or p.approach_headway == 1.
    np.testing.assert_array_equal(p.mpc.params[:, 3], prev)


def test_radar_preview_is_bounded_and_fades_with_traffic():
  from types import SimpleNamespace
  from openpilot.selfdrive.controls.lib.longitudinal_planner import radar_approach_headway
  lead = SimpleNamespace(vLead=15., dRel=70., aLeadK=-.5)
  values = [radar_approach_headway(1., 1.1, lead, 20., b, .3, .05) for b in (0., .5, 1.)]
  assert 1.162 >= values[0] > values[1] >= values[2] >= 1.
  for gap in (0., 10., 20., 65., 72., 80., 95.):
    lead.dRel = gap
    previous = 1.
    for _ in range(10):
      value = radar_approach_headway(1., previous, lead, 20., 0., .3, .05)
      assert 1. <= value <= 1.1620001 and -.030001 <= value - previous <= .050001
      previous = value
