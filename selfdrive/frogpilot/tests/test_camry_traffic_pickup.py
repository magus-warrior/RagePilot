"""Full Traffic Mode on the radar-equipped Camry."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.frogpilot.tests.test_camry_pickup import pickup_inputs
from openpilot.selfdrive.frogpilot.tests.test_starpilot_planner import Publisher


def traffic_inputs(tmp_path, speed=8., gap=17., relative=0., accel=0.):
  fixture, sm, flags = pickup_inputs(tmp_path)
  sm['frogpilotCarState'].trafficMode = True
  sm['frogpilotPlan'].trafficModeBlend = 1.
  sm['carState'].vEgo, sm['carState'].aEgo = speed, accel
  sm['modelV2'].action.desiredAcceleration = accel
  for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    lead.vLeadK = lead.vLead = speed + relative
    lead.dRel, lead.vRel, lead.aLeadK = gap, relative, max(accel, 0.)
  return lp.LongitudinalPlanner(fixture.CP, init_v=speed, init_a=accel), sm, flags


def plan(p, sm, flags, monkeypatch, index):
  stamp = 1_000_000_000 + index*50_000_000
  monkeypatch.setattr(lp, 'time', SimpleNamespace(monotonic_ns=lambda: stamp+5_000_000))
  sm.logMonoTime = dict.fromkeys(sm, stamp)
  p.update(False, sm, flags)
  assert p.mpc.solution_status == 0


@pytest.mark.parametrize('reason', ['eligible', 'standard', 'relaxed', 'brake', 'gas', 'override', 'inactive', 'off', 'partial',
                                    'red', 'stop', 'signal', 'turn', 'invalid', 'stale', 'repeat', 'switch', 'conflict',
                                    'braking', 'weak', 'close', 'nan', 'radar_error'])
def test_traffic_confirmation_and_immediate_cancellation(tmp_path, reason):
  p, sm, _ = traffic_inputs(tmp_path, relative=1.)
  cs, fp, radar, action = sm['carState'], sm['frogpilotPlan'], sm['radarState'], sm['modelV2'].action
  sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000)
  assert p._traffic_response(sm, 8., 22., 1_005_000_000) == (0., 0.)
  sm.logMonoTime = dict.fromkeys(sm, 1_050_000_000)
  if reason in ('standard', 'relaxed'): sm['controlsState'].personality = reason
  if reason == 'brake': cs.brakePressed = True
  if reason == 'gas': cs.gasPressed = True
  if reason == 'override': cs.steeringPressed = True
  if reason == 'inactive': sm['carControl'].longActive = False
  if reason == 'off': sm['frogpilotCarState'].trafficMode = False
  if reason == 'partial': fp.trafficModeBlend = .99
  if reason == 'red': fp.redLight = True
  if reason == 'stop': action.shouldStop = True
  if reason == 'signal': cs.leftBlinker = True
  if reason == 'turn': action.desiredCurvature = .01
  if reason == 'invalid': sm.valid = {**sm.valid, 'modelV2': False}
  if reason == 'stale': sm.logMonoTime['carState'] -= 101_000_000
  if reason == 'repeat': sm.logMonoTime['radarState'] = 1_000_000_000
  if reason == 'switch': radar.leadOne.radarTrackId += 1
  if reason == 'conflict': radar.leadTwo.dRel -= 1.
  if reason == 'braking': radar.leadTwo.aLeadK = -.2
  if reason == 'weak': radar.leadTwo.modelProb = .8
  if reason == 'close': radar.leadOne.dRel = radar.leadTwo.dRel = 12.
  if reason == 'nan': action.desiredAcceleration = float('nan')
  if reason == 'radar_error': radar.radarErrors = ['fault']
  assert p._traffic_response(sm, 8., 22., 1_055_000_000) == ((1., 1.) if reason == 'eligible' else (0., 0.))


def test_traffic_changes_only_soft_distance_reference(tmp_path, monkeypatch):
  p, sm, flags = traffic_inputs(tmp_path)
  base = lp.LongitudinalPlanner(p.CP, init_v=8.)
  for i in range(2):
    base.traffic_radar = None
    previous_speed = p.mpc.v_solution.copy()
    plan(base, sm, flags, monkeypatch, i)
    plan(p, sm, flags, monkeypatch, i)
    np.testing.assert_allclose(p.mpc.params, base.mpc.params)
    # Cruise limits the first step. Only the radar-limited part of the
    # horizon gets a one-metre reduction on the second observation.
    metres = (base.mpc.yref[:, 0] - p.mpc.yref[:, 0]) * (np.maximum(previous_speed, 0.) + 10.)
    assert metres[0] == 0.
    assert metres[-1] == pytest.approx(float(i))
    assert np.all(np.isclose(metres, 0.) | np.isclose(metres, float(i)))
    assert sm['frogpilotPlan'].tFollow == 1.


def test_gentle_approach_fades_before_standstill(tmp_path):
  _, sm, _ = traffic_inputs(tmp_path, .8, 7.5, -.8, -.3)
  leads = sm['radarState'].leadOne, sm['radarState'].leadTwo
  leads[1].modelProb = 0.
  offset, opening = lp.traffic_lead_response(leads, .8, .52, -.3, -.3)
  assert .6 < offset < .8 and opening == 0.
  for speed in (.25, 0.):
    for lead in leads:
      lead.vRel = -speed
    assert lp.traffic_lead_response(leads, speed, .52, -.3, -.3) == (0., 0.)
  for lead in leads:
    lead.vRel, lead.dRel = -.8, 5.5
  assert lp.traffic_lead_response(leads, .8, .52, -.3, -.3) == (0., 0.)


def test_traffic_opening_budget_reverts_on_cut_in(tmp_path, monkeypatch):
  p, sm, flags = traffic_inputs(tmp_path, 3.2, 13., 2., 1.6)
  sm['modelV2'].action.desiredCurvature = .0026
  for i, cap in enumerate([1.7, 2., 1.7]):
    if i == 2:
      sm['radarState'].leadTwo.dRel = 9.
    plan(p, sm, flags, monkeypatch, i)
    assert p.model_accel_limits[1] == pytest.approx(cap)


@pytest.mark.parametrize('reason', ['normal', 'traffic', 'fade', 'standard', 'relaxed', 'different_target', 'gas',
                                    'brake', 'steering', 'invalid', 'blink', 'experimental', 'stale', 'repeat', 'changed',
                                    'uncertain', 'conflict', 'radar_fault', 'coast', 'inactive', 'stop', 'model_only',
                                    'radar_only', 'spike', 'curve', 'red', 'fcw', 'bad_motion'])
def test_rolling_brake_uses_confirmed_approach_only(tmp_path, monkeypatch, reason):
  p, sm, flags = traffic_inputs(tmp_path, speed=18., gap=23., relative=-1.2, accel=-.1)
  cs, fp, fc, radar, controls, action = (sm['carState'], sm['frogpilotPlan'], sm['frogpilotCarState'],
                                         sm['radarState'], sm['controlsState'], sm['modelV2'].action)
  fp.trafficModeBlend = 1. if reason in ('traffic', 'fade') else 0.
  fc.trafficMode = bool(fp.trafficModeBlend)
  action.desiredAcceleration = 0. if reason == 'spike' else -.9
  for lead in (radar.leadOne, radar.leadTwo):
    lead.aLeadK = -.8
  plan(p, sm, flags, monkeypatch, 0)
  # The first radar observation is insufficient on its own. Full
  # Traffic Mode has an independent braking reference on the first tick.
  if not fc.trafficMode:
    np.testing.assert_array_equal(p.mpc.params[:, 3], 0.)
  if reason == 'fade': fp.trafficModeBlend = .35
  if reason in ('standard', 'relaxed'): controls.personality = reason
  if reason == 'different_target': fp.tFollow = 1.25
  if reason == 'gas': cs.gasPressed = True
  if reason == 'brake': cs.brakePressed = True
  if reason == 'steering': cs.steeringPressed = True
  if reason == 'invalid': sm.valid = {**sm.valid, 'modelV2': False}
  if reason == 'blink': cs.rightBlinker = True
  if reason == 'experimental': controls.experimentalMode = True
  if reason == 'changed': radar.leadOne.radarTrackId += 1
  if reason == 'uncertain': radar.leadOne.modelProb = .7
  if reason == 'conflict': radar.leadTwo.dRel -= 2.
  if reason == 'radar_fault': radar.radarErrors = ['fault']
  if reason == 'coast': fc.forceCoast = True
  if reason == 'inactive': sm['carControl'].longActive = False
  if reason == 'stop': action.shouldStop = True
  if reason == 'model_only': radar.leadOne.radar = False
  if reason == 'radar_only': action.desiredAcceleration = .7
  if reason == 'spike': action.desiredAcceleration = -.9
  if reason == 'curve': action.desiredCurvature = .004
  if reason == 'red': fp.redLight = True
  if reason == 'fcw': p.fcw = True
  if reason == 'bad_motion': radar.leadTwo.vRel = .8
  stamp = 1_050_000_000
  monkeypatch.setattr(lp, 'time', SimpleNamespace(monotonic_ns=lambda: stamp + 5_000_000))
  sm.logMonoTime = dict.fromkeys(sm, stamp)
  if reason == 'repeat': sm.logMonoTime['radarState'] -= 50_000_000
  if reason == 'stale': sm.logMonoTime['modelV2'] -= 110_000_000
  p.mpc.prev_a[:] = -.1
  p.a_desired = -.1
  p.update(False, sm, flags)
  if reason in ('normal', 'traffic', 'fade'):
    assert p.mpc.params[0, 3] < -.10
    assert min(p.mpc.params[:, 3]) <= -.39
  else:
    np.testing.assert_allclose(p.mpc.params[:, 3], -.1)


def test_rolling_brake_preserves_stronger_history_and_obstacles(tmp_path, monkeypatch):
  p, sm, flags = traffic_inputs(tmp_path, speed=16., gap=20., relative=-1., accel=-.8)
  sm['frogpilotCarState'].trafficMode = False
  sm['frogpilotPlan'].trafficModeBlend = 0.
  for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    lead.aLeadK = -.5
  plan(p, sm, flags, monkeypatch, 0)
  obstacles = p.mpc.params[:, 2].copy()
  p.mpc.prev_a[:] = -2.5
  plan(p, sm, flags, monkeypatch, 1)
  np.testing.assert_array_equal(p.mpc.params[:, 3], -2.5)
  np.testing.assert_array_equal(p.mpc.params[:, 2], obstacles)


@pytest.mark.parametrize('case', ['matched', 'opening', 'closing', 'slowing', 'model_braking', 'car_braking',
                                  'standstill', 'no_room', 'weak', 'duplicate', 'changed', 'standard', 'relaxed', 'fade'])
def test_traffic_crawl_to_rolling_transition(tmp_path, case):
  p, sm, _ = traffic_inputs(tmp_path, speed=4.2, gap=7.9, relative=.12 if case == 'opening' else 0., accel=-.2)
  fp = sm['frogpilotPlan']
  fp.tFollow = .815
  sm['modelV2'].action.desiredAcceleration = -.12
  a, b = sm['radarState'].leadOne, sm['radarState'].leadTwo
  for i in range(2):
    sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000 + i*50_000_000)
    if i:
      if case == 'closing': a.vRel = b.vRel = -.2
      if case == 'slowing': b.aLeadK = -.2
      if case == 'model_braking': sm['modelV2'].action.desiredAcceleration = -.5
      if case == 'car_braking': sm['carState'].aEgo = -.6
      if case == 'standstill': sm['carState'].standstill = True
      if case == 'no_room': a.dRel = b.dRel = 7.4
      if case == 'weak': b.modelProb = .6
      if case == 'duplicate': b.modelProb = 0.
      if case == 'changed': a.radarTrackId += 1
      if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
      if case == 'fade': fp.trafficModeBlend = .95
    offset, opening = p._traffic_response(sm, 4.2, 22., sm.logMonoTime['radarState'] + 5_000_000)
    if i and case in ('matched', 'opening'):
      assert 1. < offset <= 2.
    else:
      assert offset == 0.
    assert opening == 0.


def test_rolling_lift_when_accelerating_into_closing_lead(tmp_path, monkeypatch):
  p, sm, flags = traffic_inputs(tmp_path, speed=16., gap=20., relative=-.7, accel=1.3)
  action = sm['modelV2'].action
  action.desiredAcceleration = .1
  for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    lead.aLeadK = .3
  plan(p, sm, flags, monkeypatch, 0)
  p.mpc.prev_a[:] = 1.3
  p.a_desired = 1.3
  plan(p, sm, flags, monkeypatch, 1)
  assert 0. < min(p.mpc.params[:, 3]) < 1.1
  assert p.mpc.x0[2] == pytest.approx(1.3)


def test_crawl_transition_does_not_change_stopping_constraint(tmp_path, monkeypatch):
  p, sm, flags = traffic_inputs(tmp_path, speed=4.2, gap=7.9, accel=-.2)
  sm['frogpilotPlan'].tFollow = .815
  base = lp.LongitudinalPlanner(p.CP, init_v=4.2, init_a=-.2)
  for i in range(2):
    base.traffic_radar = None
    plan(base, sm, flags, monkeypatch, i)
    plan(p, sm, flags, monkeypatch, i)
    np.testing.assert_array_equal(p.mpc.params, base.mpc.params)
  assert np.min(p.mpc.yref[:, 0] - base.mpc.yref[:, 0]) < -.05


@pytest.mark.parametrize('case', ['confirmed', 'outside', 'low_closure', 'weak', 'slowdown_only', 'one_frame', 'changing', 'unconfirmed',
                                  'steady', 'standard', 'relaxed', 'wrong_follow', 'pull_away', 'pedal', 'signal', 'inconsistent'])
def test_fast_approach_uses_relative_stopping_distance(tmp_path, case, monkeypatch):
  # At 57 mph this range is 40 m beyond the time gap and buffer,
  # but already inside the braking-distance reference.
  p, sm, flags = traffic_inputs(tmp_path, speed=25.5, gap=71., relative=-5.25, accel=-.1)
  sm['frogpilotCarState'].trafficMode = False
  fp = sm['frogpilotPlan']
  fp.trafficModeBlend, fp.vCruise = 0., 36.
  sm['controlsState'].vCruise = 130.
  sm['modelV2'].action.desiredAcceleration = -.95
  a, b = sm['radarState'].leadOne, sm['radarState'].leadTwo
  a.aLeadK = b.aLeadK = -.5
  if case == 'one_frame': a.aLeadK = b.aLeadK = 0.
  plan(p, sm, flags, monkeypatch, 0)
  np.testing.assert_array_equal(p.mpc.params[:, 3], 0.)
  p.mpc.prev_a[:] = -.1
  p.a_desired = -.1
  if case == 'one_frame': a.aLeadK = b.aLeadK = -.5
  if case == 'outside': a.dRel = b.dRel = 85.
  if case == 'changing': a.radarTrackId += 1
  if case == 'weak': b.modelProb = .8
  if case == 'unconfirmed': b.radar = False
  if case == 'slowdown_only': sm['modelV2'].action.desiredAcceleration = 0.
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'wrong_follow': fp.tFollow = 1.2
  if case == 'pedal': sm['carState'].gasPressed = True
  if case == 'signal': sm['carState'].rightBlinker = True
  if case == 'inconsistent': b.vRel = -3.
  if case in ('pull_away', 'low_closure', 'steady'):
    delta = {'pull_away': 2., 'low_closure': -2., 'steady': 0.}[case]
    for lead in (a, b):
      lead.vLeadK = lead.vLead = 25.5 + delta
      lead.vRel = delta
      lead.dRel = 33.
  plan(p, sm, flags, monkeypatch, 1)
  np.testing.assert_allclose(p.mpc.params[:, 4], 1.2 if case == 'wrong_follow' else 1.)
  if case == 'confirmed':
    assert np.min(p.mpc.params[:, 3]) == pytest.approx(-.4)
    assert p.mpc.params[0, 3] == pytest.approx(-.25)
  else:
    np.testing.assert_allclose(p.mpc.params[:, 3], -.1)


def opening_inputs(tmp_path):
  # The 25 mph Camry trace clears the relative stopping-distance target
  # before it clears the equal-speed distance of 17 m.
  p, sm, flags = traffic_inputs(tmp_path, speed=11., gap=14.4, relative=1., accel=-.15)
  sm['modelV2'].action.desiredAcceleration = .45
  for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    lead.aLeadK = .55
  return p, sm, flags


@pytest.mark.parametrize('case', ['confirmed', 'closing', 'too_close', 'approach', 'vision', 'weak', 'disagree', 'nan',
                                  'lead_brake', 'lead_flat', 'model_brake', 'hard_brake', 'already_accelerating', 'strong_pickup',
                                  'stale', 'repeat', 'changed', 'inactive', 'gas', 'brake', 'steering', 'signal', 'coast', 'turn',
                                  'red', 'stop', 'standard', 'relaxed', 'fade', 'fault', 'invalid', 'not_drive', 'can'])
def test_traffic_pull_away_requires_two_matching_observations(tmp_path, case):
  p, sm, _ = opening_inputs(tmp_path)
  radar, cs, fp, fc = (sm[k] for k in ('radarState', 'carState', 'frogpilotPlan', 'frogpilotCarState'))
  a, b = radar.leadOne, radar.leadTwo
  action = sm['modelV2'].action

  def observe(index):
    stamp = 1_000_000_000 + index * 50_000_000
    sm.logMonoTime = dict.fromkeys(sm, stamp)
    p._traffic_response(sm, 11., 22., stamp + 5_000_000)
    return p.traffic_recovery

  if case == 'already_accelerating': p.a_desired = .10
  assert observe(0) == 0.
  if case == 'closing': b.vLead, b.vRel = 10.8, -.2
  if case == 'too_close': a.dRel = b.dRel = 13.95
  if case == 'approach':
    for lead in (a, b):
      lead.vLead, lead.vRel = 11.5, .5
  if case == 'vision': b.radar = False
  if case == 'weak': b.modelProb = .8
  if case == 'disagree': b.dRel += .5
  if case == 'nan': b.vRel = float('nan')
  if case == 'lead_brake': b.aLeadK = -.2
  if case == 'lead_flat': a.aLeadK = b.aLeadK = 0.
  if case == 'model_brake': action.desiredAcceleration = -.1
  if case == 'hard_brake': p.a_desired = -.35
  if case == 'strong_pickup': p.a_desired = .25
  if case == 'changed': b.radarTrackId += 1
  if case == 'inactive': sm['carControl'].longActive = False
  if case == 'gas': cs.gasPressed = True
  if case == 'brake': cs.brakePressed = True
  if case == 'steering': cs.steeringPressed = True
  if case == 'signal': cs.leftBlinker = True
  if case == 'coast': fc.forceCoast = True
  if case == 'turn': action.desiredCurvature = .01
  if case == 'red': fp.redLight = True
  if case == 'stop': action.shouldStop = True
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'fade': fp.trafficModeBlend = .975
  if case == 'fault': radar.radarErrors = ['fault']
  if case == 'invalid': sm.valid['radarState'] = False
  if case == 'not_drive': cs.gearShifter = 'reverse'
  if case == 'can': cs.canValid = False
  weight = observe({'stale': 3, 'repeat': 0}.get(case, 1))
  assert weight == pytest.approx(1. if case == 'confirmed' else 0.)
  if case == 'confirmed':
    p.a_desired = .1
    assert observe(2) == pytest.approx(1.)
    b.radarTrackId += 1
    assert observe(3) == 0.
    assert observe(4) == 0.


@pytest.mark.parametrize('case', ['rising', 'falling', 'flat', 'toggle', 'fcw', 'experimental'])
def test_traffic_pull_away_only_advances_mild_rising_history(tmp_path, monkeypatch, case):
  p, sm, flags = opening_inputs(tmp_path)
  plan(p, sm, flags, monkeypatch, 0)
  p.a_desired = -.15
  slope = {'flat': 0., 'falling': -.1}.get(case, .45)
  history = -.15 + slope * np.minimum(lp.T_IDXS_MPC, 1.)
  p.mpc.prev_a = history.copy()
  if case == 'toggle': flags.ragepilot_responsive_takeoff = False
  if case == 'fcw': p.fcw = True
  if case == 'experimental': sm['controlsState'].experimentalMode = True
  plan(p, sm, flags, monkeypatch, 1)
  change = p.mpc.params[:, 3] - history
  if case == 'rising':
    assert max(change) == pytest.approx(.075)
    assert np.all(change >= 0.)
    assert np.all(change[(lp.T_IDXS_MPC == 0.) | (lp.T_IDXS_MPC >= 1.)] == 0.)
    assert p.mpc.x0[2] == pytest.approx(-.15)
    base, sm_base, flags_base = opening_inputs(tmp_path)
    flags_base.ragepilot_responsive_takeoff = False
    plan(base, sm_base, flags_base, monkeypatch, 0)
    base.a_desired = -.15
    base.mpc.prev_a = history.copy()
    plan(base, sm_base, flags_base, monkeypatch, 1)
    np.testing.assert_array_equal(p.mpc.params[:, 2], base.mpc.params[:, 2])
    np.testing.assert_array_equal(p.mpc.yref, base.mpc.yref)
    np.testing.assert_array_equal(p.mpc.params[:, 4], 1.)
  else:
    np.testing.assert_allclose(change, 0.)


@pytest.mark.parametrize('case', ['confirmed', 'neutral', 'single', 'weaker', 'positive', 'distant', 'still_opening', 'disagree',
                                  'no_drop', 'weak_drop', 'weak', 'vision', 'mismatch', 'stale', 'repeat', 'new_track', 'normal',
                                  'partial', 'standard', 'relaxed', 'inactive', 'signal', 'override', 'fcw', 'strong_plan'])
def test_confirmed_braking_while_range_is_increasing(tmp_path, monkeypatch, case):
  # The lead is still faster on the second frame. The ordinary
  # range-rate braking reference remains zero at this point.
  p, sm, flags = traffic_inputs(tmp_path, speed=11., gap=17.5, relative=1., accel=.5)
  radar, fp, action = sm['radarState'], sm['frogpilotPlan'], sm['modelV2'].action
  action.desiredAcceleration = {'positive': .1, 'neutral': 0., 'weaker': 0.}.get(case, -1.2)
  leads = radar.leadOne, radar.leadTwo
  for lead in leads:
    lead.aLeadK = {'weaker': -2., 'single': 0.}.get(case, -3.5)
  p.mpc.prev_a[:] = .5
  plan(p, sm, flags, monkeypatch, 0)
  np.testing.assert_array_equal(p.mpc.params[:, 3], .5)

  relative = {'no_drop': 1., 'weak_drop': .98, 'still_opening': 2.}.get(case, .825)
  for lead in leads:
    lead.vLeadK = lead.vLead = 11. + relative
    lead.vRel = relative
    if case == 'single': lead.aLeadK = -3.5
    if case == 'distant': lead.dRel = 21.
  if case == 'weak': leads[1].modelProb = .75
  if case == 'disagree': leads[1].aLeadK = -2.5
  if case == 'mismatch': leads[1].dRel -= 1.
  if case == 'vision': leads[1].radar = False
  if case == 'new_track': leads[0].radarTrackId += 1
  if case == 'normal': sm['frogpilotCarState'].trafficMode = False
  if case == 'partial': fp.trafficModeBlend = .9
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'inactive': sm['carControl'].longActive = False
  if case == 'signal': sm['carState'].leftBlinker = True
  if case == 'override': sm['carState'].gasPressed = True
  if case == 'fcw': p.fcw = True
  initial = -2.5 if case == 'strong_plan' else .5
  p.mpc.prev_a[:] = p.a_desired = initial
  plan(p, sm, flags, monkeypatch, {'stale': 3, 'repeat': 0}.get(case, 1))
  if case in ('confirmed', 'neutral'):
    # The 0.30 braking cue gradually discounts positive history.
    reference = .5 * (1. - .30 / lp.TRAFFIC_LEAD_MAX_DECEL) - .30
    assert p.mpc.params[-1, 3] == pytest.approx(reference)
    assert p.mpc.params[0, 3] == pytest.approx((.5 + reference) / 2.)
    assert p.mpc.x0[2] == pytest.approx(.5)
    np.testing.assert_array_equal(p.mpc.params[:, 4], 1.)
  else:
    np.testing.assert_allclose(p.mpc.params[:, 3], initial)


# At 8 m/s, 0.05 m/s of closure uses 0.1595 m for stopping and
# another 0.025 m over the next half second. Only 0.3155 m remains.
@pytest.mark.parametrize('room, relative, expected', [(-1.5, -.05, 1.5775), (-1.8, 0., 1.), (-2., 0., 0.), (0., -.2, 0.)])
def test_traffic_moving_allowance_tapers_before_the_buffer(tmp_path, room, relative, expected):
  speed = 8.
  _, sm, _ = traffic_inputs(tmp_path, speed=speed, gap=speed + lp.STOP_DISTANCE + room, relative=relative)
  leads = sm['radarState'].leadOne, sm['radarState'].leadTwo
  allowance, braking, release = lp.traffic_history_weights(leads, speed, 1., 0., 0.)
  assert allowance == pytest.approx(expected, abs=1e-5)
  assert braking == release == 0.


@pytest.mark.parametrize('case', ['confirmed', 'no_gas', 'inactive', 'standard', 'relaxed', 'continued', 'brake', 'invalid',
                                  'no_model', 'short_data', 'nonfinite', 'clear', 'long_path', 'repeat', 'gap', 'stale',
                                  'off', 'disabled', 'can', 'fast', 'gear', 'released_twice'])
def test_gas_handoff_requires_continuous_short_decelerating_path(tmp_path, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=13.75)
  flags.conditional_experimental_mode = True
  flags.conditional_model_stop_time = 9.
  cs, ctrl, cc, model = (sm[k] for k in ('carState', 'controlsState', 'carControl', 'modelV2'))
  model.action.desiredAcceleration = -.4
  model.position.x = (np.array(lp.ModelConstants.T_IDXS) * 8.).tolist()
  cs.gasPressed, cc.longActive, ctrl.longControlState = case != 'no_gas', False, 'off'

  def observe(index):
    stamp = 1_000_000_000 + index * 50_000_000
    sm.logMonoTime = dict.fromkeys(sm, stamp)
    if index and case == 'stale': sm.logMonoTime['carState'] -= 101_000_000
    return p._coast_after_gas(sm, flags, stamp + 5_000_000)

  assert not observe(0)
  cs.gasPressed, cc.longActive, ctrl.longControlState = False, True, 'pid'
  if case == 'inactive': cc.longActive = False
  if case in ('standard', 'relaxed'): ctrl.personality = case
  if case == 'brake': cs.brakePressed = True
  if case == 'invalid': sm.valid['modelV2'] = False
  if case == 'no_model': model.action.longitudinalValid = False
  if case == 'short_data': model.position.x = []
  if case == 'nonfinite': model.position.x[-1] = float('nan')
  if case == 'clear': model.action.desiredAcceleration = 0.
  if case == 'long_path': model.position.x[-1] = 130.
  if case == 'off': flags.conditional_experimental_mode = False
  if case == 'disabled': flags.conditional_model_stop_time = 0.
  if case == 'can': cs.canValid = False
  if case == 'fast': cs.vEgo = 22.
  if case == 'gear': cs.gearShifter = 'reverse'
  if case == 'continued':
    for i in range(1, 61):
      assert observe(i)
    assert not observe(64)
    assert not observe(65)
  elif case == 'released_twice':
    assert observe(1)
    model.action.desiredAcceleration = .2
    assert not observe(2)
    model.action.desiredAcceleration = -.5
    assert not observe(3)
  else:
    assert observe({'repeat': 0, 'gap': 3}.get(case, 1)) == (case == 'confirmed')


@pytest.mark.parametrize('profile', ['aggressive', 'standard', 'relaxed'])
def test_cruise_handoff_ceiling_is_temporary_and_keeps_braking_authority(tmp_path, monkeypatch, profile):
  p, sm, flags = traffic_inputs(tmp_path, speed=13.75)
  cs, ctrl, cc, model, fp = (sm[k] for k in ('carState', 'controlsState', 'carControl', 'modelV2', 'frogpilotPlan'))
  flags.conditional_experimental_mode, flags.conditional_model_stop_time = True, 9.
  sm['frogpilotCarState'].trafficMode, fp.trafficModeBlend = False, 0.
  sm['radarState'].leadOne.status = sm['radarState'].leadTwo.status = False
  ctrl.personality = profile
  model.action.desiredAcceleration = -.4
  model.position.x = (np.array(lp.ModelConstants.T_IDXS) * 8.).tolist()
  model.meta.laneChangeState = 'laneChangeStarting'
  cs.leftBlinker, cs.gasPressed, cc.longActive, ctrl.longControlState = True, True, False, 'off'
  plan(p, sm, flags, monkeypatch, 0)
  normal = p.model_accel_limits
  assert normal[1] > 0.
  cs.gasPressed, cc.longActive, ctrl.longControlState = False, True, 'pid'
  for i in range(1, 13):
    plan(p, sm, flags, monkeypatch, i)
    assert p.model_accel_limits == ((normal[0], 0.) if profile == 'aggressive' else normal)
  model.action.desiredAcceleration = .1
  plan(p, sm, flags, monkeypatch, 13)
  assert p.model_accel_limits == normal


@pytest.mark.parametrize('case', ['confirmed', 'fcw', 'stale', 'conflict', 'stop', 'off', 'lost', 'strong_brake',
                                  'already_positive', 'falling', 'standard', 'relaxed'])
def test_traffic_coast_preview_cannot_cross_zero_or_change_the_solution(tmp_path, monkeypatch, case):
  p, sm, flags = opening_inputs(tmp_path)
  plan(p, sm, flags, monkeypatch, 0)
  p.a_desired = -.15
  p.mpc.prev_a = -.15 + .45 * np.minimum(lp.T_IDXS_MPC, 1.)
  if case == 'conflict': sm['radarState'].leadTwo.aLeadK = -.5
  if case == 'lost': sm['radarState'].leadOne.status = False
  if case == 'off': flags.ragepilot_responsive_takeoff = False
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  plan(p, sm, flags, monkeypatch, 1)
  if case == 'fcw': p.fcw = True
  # Supply a known rising solution at publication to isolate the last step.
  t = np.array(lp.CONTROL_N_T_IDX)
  a = {'strong_brake': -.65, 'already_positive': .2}.get(case, -.2)
  jerk = -.1 if case == 'falling' else .5
  p.a_desired_trajectory = a + jerk * t
  p.v_desired_trajectory = 11. + a*t + .5*jerk*t**2
  if case == 'stop':
    p.v_desired_trajectory[:] = 0.
    p.a_desired_trajectory[:] = .15
  action_t = p.CP.longitudinalActuatorDelay + lp.DT_MDL
  original, stopping = lp.get_accel_from_plan(p.v_desired_trajectory, p.a_desired_trajectory,
                                              action_t=action_t, vEgoStopping=flags.vEgoStopping)
  history = p.mpc.prev_a.copy()
  msg = lp.messaging.new_message('longitudinalPlan')
  msg.logMonoTime = sm.logMonoTime['modelV2'] + (105_000_000 if case == 'stale' else 5_000_000)
  monkeypatch.setattr(lp.messaging, 'new_message', lambda service: msg)
  pm = Publisher()
  p.publish(False, False, sm, pm, flags)
  out = pm.message.longitudinalPlan
  if case == 'confirmed':
    assert original < out.aTarget <= min(0., original + .05001)
  else:
    assert out.aTarget == pytest.approx(original, abs=1e-5)
  assert out.shouldStop == stopping
  np.testing.assert_array_equal(p.mpc.prev_a, history)


@pytest.mark.parametrize("case", ["opening", "first", "first_or_changed", "stale", "duplicate", "coast", "driver", "brake",
                                  "signal", "stop", "red", "short", "lead_brake", "weak", "model_brake", "standard",
                                  "relaxed", "full_traffic", "not_rising", "short_path", "gas", "inactive", "coasting", "narrowing"])
def test_aggressive_coast_releases_only_negative_history(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=11.8, gap=18.7, relative=1., accel=-.26)
  cs, model, fp, radar = (sm[k] for k in ('carState', 'modelV2', 'frogpilotPlan', 'radarState'))
  fp.trafficModeBlend = .55
  model.action.desiredAcceleration = .36
  model.position.x = [i*4. for i in range(33)]
  for lead in (radar.leadOne, radar.leadTwo):
    lead.aLeadK = .45
  plan(p, sm, flags, monkeypatch, 0)
  if case == 'first': p.opening_coast = None
  cs.aEgo = -.15 if case == 'coasting' else -.28
  for lead in (radar.leadOne, radar.leadTwo):
    lead.dRel += -.05 if case == 'narrowing' else .05
  if case == 'first_or_changed':
    for lead in (radar.leadOne, radar.leadTwo):
      lead.radarTrackId += 1
  if case == 'coast': sm['frogpilotCarState'].forceCoast = True
  if case == 'driver': cs.steeringPressed = True
  if case == 'brake': cs.brakePressed = True
  if case == 'gas': cs.gasPressed = True
  if case == 'inactive': sm['carControl'].longActive = False
  if case == 'signal': cs.rightBlinker = True
  if case == 'stop': model.action.shouldStop = True
  if case == 'red': fp.redLight = True
  if case == 'short': radar.leadOne.dRel = radar.leadTwo.dRel = 15.
  if case == 'lead_brake': radar.leadTwo.aLeadK = -.3
  if case == 'weak': radar.leadTwo.modelProb = .89
  if case == 'model_brake': model.action.desiredAcceleration = -.1
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'full_traffic': fp.trafficModeBlend = 1.
  if case == 'short_path': model.position.x = [i for i in range(33)]
  p.a_desired = -.12
  times = lp.T_IDXS_MPC
  before = -.12 + (-.2 if case == 'not_rising' else .20) * times
  p.mpc.prev_a = before.copy()
  saved = []
  orig = p.mpc.update

  def capture(*args, **kwargs):
    saved.append(p.mpc.prev_a.copy())
    return orig(*args, **kwargs)

  monkeypatch.setattr(p.mpc, 'update', capture)
  plan(p, sm, flags, monkeypatch, {'duplicate': 0, 'stale': 3}.get(case, 1))
  if case == 'opening':
    assert np.any(saved[0] > before)
    assert np.all(saved[0] >= before)
    assert np.all(saved[0] <= np.maximum(before, 0.))
    assert np.all(saved[0][times >= 1.] == before[times >= 1.])
    assert saved[0][0] == before[0]
  else:
    np.testing.assert_array_equal(saved[0], before)


@pytest.mark.parametrize('case', [
  'excess', 'first', 'repeat', 'gap', 'switch', 'conflict', 'missing', 'weak', 'closing', 'tracking',
  'braking', 'short', 'short_path', 'stop', 'red', 'turn', 'blind_curve', 'override', 'coast', 'inactive',
  'driver', 'gas', 'brake', 'partial', 'standard', 'relaxed', 'off', 'deceleration', 'history',
])
def test_traffic_surplus_advances_only_positive_matched_history(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=9., gap=23., relative=1.2, accel=.35)
  cs, cc, fp, model, radar = (sm[k] for k in ('carState', 'carControl', 'frogpilotPlan', 'modelV2', 'radarState'))
  model.position.x = [i*3. for i in range(33)]
  for lead in (radar.leadOne, radar.leadTwo):
    lead.aLeadK = .4
  plan(p, sm, flags, monkeypatch, 0)
  if case == 'first': p.surplus_radar = None
  if case == 'switch':
    for lead in (radar.leadOne, radar.leadTwo):
      lead.radarTrackId += 1
  if case == 'conflict': radar.leadTwo.dRel -= 1.
  if case == 'missing': radar.leadTwo.status = False
  if case == 'weak': radar.leadTwo.modelProb = .9
  if case == 'closing': radar.leadOne.vRel = -.3
  if case == 'tracking': cs.aEgo = 1.
  if case == 'braking': radar.leadTwo.aLeadK = -.1
  if case == 'short': radar.leadOne.dRel = radar.leadTwo.dRel = 18.
  if case == 'short_path': model.position.x = [i for i in range(33)]
  if case == 'stop': model.action.shouldStop = True
  if case == 'red': fp.redLight = True
  if case == 'turn': cs.leftBlinker = True
  if case == 'blind_curve': model.action.desiredCurvature = .02
  if case == 'override': cs.steeringPressed = True
  if case == 'coast': sm['frogpilotCarState'].forceCoast = True
  if case == 'inactive': cc.longActive = False
  if case == 'driver': model.meta.laneChangeState = 'laneChangeStarting'
  if case == 'gas': cs.gasPressed = True
  if case == 'brake': cs.brakePressed = True
  if case == 'partial': fp.trafficModeBlend = .90
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'off': flags.ragepilot_responsive_takeoff = False
  if case == 'deceleration': model.action.desiredAcceleration = -.1
  p.a_desired = .35
  times = lp.T_IDXS_MPC
  before = np.full_like(times, .35)
  if case == 'history': before[2] = -.01
  p.mpc.prev_a = before.copy()
  saved = []
  orig = p.mpc.update

  def capture(*args, **kwargs):
    saved.append(p.mpc.prev_a.copy())
    return orig(*args, **kwargs)

  monkeypatch.setattr(p.mpc, 'update', capture)
  plan(p, sm, flags, monkeypatch, {'repeat': 0, 'gap': 3}.get(case, 1))
  delta = saved[0] - before
  if case == 'excess':
    assert 0. < delta.max() <= .075 + 1e-9
    assert delta.min() == 0. and delta[0] == 0. and np.all(delta[times >= 1.5] == 0.)
    assert np.all(p.mpc.params[:, 4] == 1.)
  else:
    np.testing.assert_array_equal(saved[0], before)


@pytest.mark.parametrize('field,value', [('vRel', float('nan')), ('aLeadK', float('nan')), ('modelProb', .8),
                                         ('dRel', 18.), ('vLead', 8.5), ('aLeadK', -.1), ('yRel', 1.1)])
def test_traffic_surplus_rejects_inconsistent_or_nonfinite_leads(tmp_path, field, value):
  _, sm, _ = traffic_inputs(tmp_path, speed=9., gap=23., relative=1.2, accel=.35)
  leads = sm['radarState'].leadOne, sm['radarState'].leadTwo
  assert lp.traffic_surplus_weight(leads, 9., .35, .35, .35) > 0.
  setattr(leads[1], field, value)
  assert lp.traffic_surplus_weight(leads, 9., .35, .35, .35) == 0.


@pytest.mark.parametrize('case', [
  'clear', 'first', 'no_radar', 'missing', 'close', 'closing', 'stopped', 'other', 'weak', 'radar', 'bad_speed',
  'lead_brake', 'model_brake', 'duplicate', 'stale', 'expired', 'blind_curve', 'stop', 'signal', 'gas', 'brake',
  'off', 'inactive', 'standard', 'relaxed', 'short_path', 'not_rising', 'force', 'fault', 'no_cruise',
])
def test_aggressive_lead_exit_needs_a_confirmed_clear_path(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=10., gap=17., relative=.3, accel=-1.)
  cs, model, radar = (sm[k] for k in ('carState', 'modelV2', 'radarState'))
  sm['frogpilotPlan'].trafficModeBlend = .5
  model.position.x = [i*2. for i in range(33)]
  model.action.desiredAcceleration = -1.6
  radar.mdMonoTime = 950_000_000
  radar.leadTwo.modelProb = .93
  if case == 'no_radar': radar.leadOne.radar = False
  plan(p, sm, flags, monkeypatch, 0)
  for lead in (radar.leadOne, radar.leadTwo):
    lead.radar, lead.radarTrackId = False, -1
    lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = 45., 6., 6., -4.
    lead.aLeadK, lead.aLeadTau = -.1, .3
  radar.leadTwo.modelProb = .8
  for index in range(1, 4):
    model.action.desiredAcceleration = -1.3 + .05*index
    radar.mdMonoTime += 50_000_000
    before = p.mpc.prev_a.copy()
    plan(p, sm, flags, monkeypatch, index)
    np.testing.assert_array_equal(p.mpc.params[:, 3], before)
  if case == 'first': p.lead_exit = p.lead_exit._replace(clear_since=0)
  if case == 'missing': radar.leadTwo.status = False
  if case == 'close': radar.leadTwo.dRel = 12.
  if case == 'closing': radar.leadOne.dRel = radar.leadTwo.dRel = 35.
  if case == 'stopped': radar.leadTwo.vLead = 0.
  if case == 'other': radar.leadTwo.dRel = 52.
  if case == 'weak': radar.leadOne.modelProb = .88
  if case == 'radar': radar.leadTwo.radar = True
  if case == 'bad_speed': radar.leadOne.vRel = 2.
  if case == 'lead_brake': radar.leadTwo.aLeadK = -1.
  if case == 'model_brake': model.action.desiredAcceleration = -1.7
  if case == 'expired': p.lead_exit = p.lead_exit._replace(radar_frame=-1_000_000_000)
  if case == 'blind_curve': model.action.desiredCurvature = .02
  if case == 'stop': model.action.shouldStop = True
  if case == 'signal': cs.leftBlinker = True
  if case == 'gas': cs.gasPressed = True
  if case == 'brake': cs.brakePressed = True
  if case == 'off': flags.ragepilot_responsive_takeoff = False
  if case == 'inactive': sm['carControl'].longActive = False
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'short_path': model.position.x = [i for i in range(33)]
  if case == 'force': sm['controlsState'].forceDecel = True
  if case == 'fault': radar.radarErrors = ['fault']
  if case == 'no_cruise': p.mpc.source = 'lead0'
  if case != 'duplicate': radar.mdMonoTime += 50_000_000
  times = lp.T_IDXS_MPC
  before = -.8 + (-.1 if case == 'not_rising' else 1.5) * times
  p.mpc.prev_a = before.copy()
  plan(p, sm, flags, monkeypatch, 7 if case == 'stale' else 4)
  after = p.mpc.params[:, 3]
  if case == 'clear':
    assert np.any(after > before)
    assert np.all(after >= before)
    assert np.all(after <= np.maximum(before, 0.))
    assert np.all(after[times >= 1.] == before[times >= 1.])
    assert after[0] == before[0]
    assert np.all(p.mpc.params[:, 4] == 1.)
  else:
    np.testing.assert_array_equal(after, before)


@pytest.mark.parametrize('case', ['near', 'secondary', 'far', 'stronger', 'expired', 'stale', 'brake', 'standard'])
def test_lead_exit_reversal_cannot_exceed_released_history(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=10., gap=17., relative=-2., accel=-.4)
  radar = sm['radarState']
  radar.mdMonoTime = 950_000_000
  if case in ('secondary', 'far'): radar.leadOne.dRel = 45.
  if case == 'far': radar.leadTwo.dRel = 45.
  if case == 'standard': sm['controlsState'].personality = case
  if case == 'brake': sm['carState'].brakePressed = True
  reference = np.full_like(lp.T_IDXS_MPC, -.8)
  released = np.zeros_like(reference)
  released[1:4] = [.02, .10, .20]
  start = -100_000_000 if case == 'expired' else 850_000_000
  frame = 950_000_000 if case == 'stale' else 900_000_000
  p.exit_braking = lp.ExitBraking(start, frame, reference, released)
  p.mpc.prev_a[:] = -.9 if case == 'stronger' else -.4
  before = p.mpc.prev_a.copy()
  plan(p, sm, flags, monkeypatch, 0)
  after = p.mpc.params[:, 3]
  if case in ('near', 'secondary'):
    restored = before - after
    assert restored[1] == pytest.approx(.02)
    assert restored[2] == pytest.approx(.06)
    assert np.all(restored <= released + 1e-9)
    np.testing.assert_allclose(p.exit_braking.remaining, released - restored, atol=1e-9)
  else:
    np.testing.assert_array_equal(after, before)
