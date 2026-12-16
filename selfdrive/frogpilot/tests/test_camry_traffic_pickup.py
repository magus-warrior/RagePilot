"""Full Traffic Mode on the radar-equipped Camry."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.frogpilot.tests.test_camry_pickup import pickup_inputs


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
