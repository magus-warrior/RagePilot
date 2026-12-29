"""Camry moving reference, acceleration history and per-lead measurements."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import moving_lead_comfort_reduction
from openpilot.selfdrive.frogpilot.diagnostics import radar_leads
from openpilot.selfdrive.frogpilot.tests.test_camry_freeway_following import freeway_case


pytestmark = pytest.mark.usefixtures('stock_closing_reference')


@pytest.fixture
def stock_closing_reference(monkeypatch):
  """These cases pin the earlier allowances on their own. test_aggressive_closing_law.py covers the closing law."""
  monkeypatch.setattr('openpilot.selfdrive.controls.lib.longitudinal_planner.closing_brake_at', lambda speed: 2.5)


@pytest.mark.parametrize('case', [
  'excess', 'matched', 'small', 'closing', 'slowing', 'second', 'weak', 'cut', 'brake', 'gas', 'signal',
  'standard', 'relaxed', 'headway', 'traffic', 'age', 'radar', 'coast', 'inactive', 'model', 'curve',
  'predicted_braking', 'inside', 'slowing_fast', 'at_limit', 'zero', 'display', 'invalid', 'stopped', 'duplicate', 'stale', 'fast', 'slow',
])
def test_confirmed_freeway_surplus_changes_comfort_not_accel_history(tmp_path, monkeypatch, case):
  p, sm, toggles = freeway_case(tmp_path)
  cs, controls, fp, model, radar = (sm[k] for k in ('carState', 'controlsState', 'frogpilotPlan', 'modelV2', 'radarState'))
  lead = radar.leadOne
  cs.aEgo = 0.
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 36., 28., 0., 0.
  monkeypatch.setattr(lp, 'time', SimpleNamespace(monotonic_ns=lambda: 1_055_000_000))
  p.mpc.prev_a[:] = .02
  p.update(False, sm, toggles)
  np.testing.assert_allclose(p.mpc.params[:, 3], .02)
  sm.logMonoTime = dict.fromkeys(sm, 1_050_000_000)
  if case == 'inside': lead.dRel = 30.
  if case == 'at_limit': model.action.desiredAcceleration = -.5
  if case == 'slowing_fast': lead.aLeadK = -.5
  if case == 'matched': lead.dRel = 32.
  if case == 'small': lead.dRel = 32.2
  if case == 'closing': lead.dRel, lead.vLead, lead.vRel = 32., 27.7, -.3
  if case == 'slowing': lead.aLeadK = -.01
  if case == 'second':
    radar.leadTwo = radar.leadOne
    radar.leadTwo.aLeadK = -1.
  if case == 'weak': lead.modelProb = .89
  if case == 'cut': lead.radarTrackId += 1
  if case == 'brake': cs.brakePressed = True
  if case == 'gas': cs.gasPressed = True
  if case == 'signal': cs.rightBlinker = True
  if case in ('standard', 'relaxed'): controls.personality = case
  if case == 'headway': fp.tFollow = 1.25
  if case == 'traffic': fp.trafficModeBlend = 1.
  if case == 'age': sm.logMonoTime['carState'] -= 150_000_000
  if case == 'radar': lead.radar = False
  if case == 'coast': sm['frogpilotCarState'].forceCoast = True
  if case == 'inactive': sm['carControl'].longActive = False
  if case == 'model': model.action.shouldStop = True
  if case == 'curve': model.action.desiredCurvature = .003
  if case == 'display': cs.vEgoCluster = 28.5
  if case == 'invalid': sm.valid['radarState'] = False
  if case == 'stopped': lead.vLead = 0.
  if case == 'duplicate': sm.logMonoTime['radarState'] -= 50_000_000
  if case == 'stale': sm.logMonoTime['radarState'] -= 200_000_000
  if case == 'fast': cs.vEgo = 36.
  if case == 'slow': cs.vEgo = 20.
  p.a_desired = 0.
  p.mpc.prev_a[:] = 0. if case == 'zero' else .02
  if case == 'predicted_braking': p.mpc.prev_a[2] = -.01
  original = p.mpc.prev_a.copy()
  p.update(False, sm, toggles)
  assert p.mpc.solution_status == 0
  applied = p.mpc.params[:, 3]
  np.testing.assert_allclose(p.mpc.params[:, 4], fp.tFollow)
  np.testing.assert_array_equal(applied, original)
  # The old acceleration-history adjustment could not close a surplus
  # from coast. Compare the actual MPC comfort reference for each node.
  speed = p.mpc.x0[1]
  distance = -p.mpc.yref[:, 0] * (speed + 10.)
  base = moving_lead_comfort_reduction(lead, speed, fp.tFollow)
  if case in ('excess', 'display', 'zero', 'slowing', 'matched', 'small', 'predicted_braking'):
    assert base < max(distance) <= base + 2.00001
  else:
    assert max(distance) <= base + .00001


def test_time_gap_uses_fresh_radar_and_vehicle_speed(tmp_path):
  _, sm, _ = freeway_case(tmp_path)
  lead = sm['radarState'].leadOne
  lead.dRel = 34.
  assert radar_leads(sm, 1.05, 30.)[0]['time_gap_s'] == pytest.approx(1.13333)
  assert radar_leads(sm, 1.05, 0.)[0]['time_gap_s'] is None
  assert radar_leads(sm, 1.05, None)[0]['time_gap_s'] is None
  assert radar_leads(sm, 1.25, 30.) is None
  lead.radar = False
  assert radar_leads(sm, 1.05, 30.)[0]['time_gap_s'] is None


@pytest.mark.parametrize('side', [-1., 1.])
def test_small_steering_error_steps_are_smoothed_and_reset(side):
  from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import SteeringErrorFilter
  filt = SteeringErrorFilter()
  def sample(value, enabled=True):
    return side * filt.update(side * value, enabled)

  assert sample(.02) == pytest.approx(.02)
  assert sample(.04) == pytest.approx(.03)
  assert sample(.02) == pytest.approx(.08 / 3.)
  assert sample(.02, False) == .02
  assert sample(.04) == .04
  assert sample(-.01) == -.01
  assert sample(-.08) == -.08
  assert sample(0.) == 0.
  assert sample(.09) == .09
  assert sample(.10) == .10
  assert sample(.09) == .09
  for i in range(100):
    raw = .03 + (i % 4) * .007
    assert abs(sample(raw) - raw) <= .020001


@pytest.mark.parametrize('side', [-1., 1.])
def test_wheel_angle_steps_across_zero_preserve_fresh_error_direction(side):
  from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import SteeringErrorFilter
  filt = SteeringErrorFilter()
  # At 70 mph the wheel signal regularly moves the acceleration estimate
  # by about .024 m/s² and back while the desired path barely changes.
  raw = [side*x for x in [.012, .012, -.012, -.012] * 8]
  out = [filt.update(x, True) for x in raw]
  assert max(map(abs, out[4:])) <= .002401
  assert all(x*y >= 0. and abs(y-x) <= .020001 for x, y in zip(raw, out))
  assert filt.update(0., True) == 0.
  assert filt.update(.06*side, True) == .06*side
  assert filt.update(-.06*side, True) == -.06*side
  assert filt.update(.001*side, False) == .001*side
  assert filt.update(-.001*side, True) == -.001*side


@pytest.mark.parametrize('side', [-1., 1.])
def test_small_sustained_change_reaches_full_feedback_within_one_camera_frame(side):
  from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import SteeringErrorFilter
  filt = SteeringErrorFilter()
  for _ in range(5):
    filt.update(.02*side, True)
  response = [side*filt.update(-.02*side, True) for _ in range(5)]
  assert all(-.02 <= value <= 0. for value in response)
  assert response[-1] == pytest.approx(-.02)
  # Even after a full history the filter may move a fresh sample by
  # at most .02 m/s², including on a reversal.
  assert filt.update(.021*side, True) == pytest.approx(.001*side)


@pytest.mark.parametrize('side', [-1., 1.])
def test_camry_steady_feedback_keeps_small_wheel_steps_within_toyota_rate(side):
  from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller
  ctrl = controller()
  cs = SimpleNamespace(vEgo=31., steeringAngleDeg=0., steeringRateDeg=0., steeringPressed=False, steeringTorque=0.,
                       steerFaultTemporary=False, steerFaultPermanent=False, canValid=True, leftBlinker=False,
                       rightBlinker=False, brakePressed=False, gasPressed=False)
  model = SimpleNamespace(meta=SimpleNamespace(laneChangeState='off', turnDirection='none'))
  params = SimpleNamespace(angleOffsetDeg=0., roll=0.)
  vm = SimpleNamespace(calc_curvature=lambda angle, v, roll: -measured/v**2 if angle else 0.)
  cs.steeringAngleDeg = side
  commands = []
  for step in [.012, .012, -.012, -.012] * 8:
    measured = side*(.18 + step)
    command, _, state = ctrl.update(True, cs, vm, params, False, .18*side/cs.vEgo**2, False, .22, None, model, None)
    assert state.actualLateralAccel == pytest.approx(measured)
    assert state.desiredLateralAccel == pytest.approx(.18*side)
    commands.append(command)
  assert max(abs(x-y) for x, y in zip(commands[5:], commands[6:])) < .01
  cs.steeringPressed, cs.steeringTorque = True, side*150.
  assert ctrl.update(True, cs, vm, params, False, .18*side/cs.vEgo**2, False, .22, None, model, None)[0] == 0.
  assert not ctrl.error_filter.errors


@pytest.mark.parametrize('slot', [0, 1])
@pytest.mark.parametrize('block', ['cut', 'closing', 'decelerating', 'off_lane', 'invalid', 'weak', 'inside', 'vision'])
def test_either_lead_can_cancel_moving_allowance(slot, block):
  leads = [SimpleNamespace(status=True, radar=True, radarTrackId=i, dRel=36., vLead=28., vRel=0.,
                           aLeadK=0., modelProb=1., yRel=0.) for i in range(2)]
  assert lp.freeway_gap_adjustments(leads, 28.) == (2., 3.75)
  lead = leads[slot]
  if block == 'cut': lead.dRel = 18.
  if block == 'closing': lead.vRel, lead.vLead = -.7, 27.3
  if block == 'decelerating': lead.aLeadK = -.5
  if block == 'off_lane': lead.yRel = 1.1
  if block == 'invalid': lead.vRel = float('nan')
  if block == 'weak': lead.modelProb = .94
  if block == 'inside': lead.dRel = 31.
  if block == 'vision': lead.radar = False
  assert lp.freeway_gap_adjustments(leads, 28.) == (0., 0.)


@pytest.mark.parametrize('case', ['clear', 'coast', 'negative', 'planned_brake', 'slowing', 'change', 'standard', 'relaxed',
                                  'unpaired', 'brake', 'gas', 'closing', 'weak', 'model_brake', 'turn', 'traffic', 'stale'])
def test_freeway_positive_plan_and_gap_allowance_are_exclusive(tmp_path, monkeypatch, case):
  p, sm, toggles = freeway_case(tmp_path)
  cs, controls, model, radar = (sm[k] for k in ('carState', 'controlsState', 'modelV2', 'radarState'))
  # Reproduce the long closing transition with a positive acceleration
  # plan and a radar obstacle just beyond the current cruise reference.
  cs.aEgo = .04
  lead = radar.leadOne
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 39., 27.725, -.275, .10
  monkeypatch.setattr(lp, 'time', SimpleNamespace(monotonic_ns=lambda: 1_055_000_000))
  p.a_desired = .05
  p.mpc.prev_a[:] = .05
  p.update(False, sm, toggles)
  np.testing.assert_allclose(p.mpc.params[:, 3], .05)
  sm.logMonoTime = dict.fromkeys(sm, 1_050_000_000)
  p.a_desired = .05
  p.mpc.prev_a[:] = .05
  if case == 'coast': p.a_desired = 0.
  if case == 'negative': p.a_desired = -.01
  if case == 'planned_brake': p.mpc.prev_a[3] = -.01
  if case == 'slowing': lead.aLeadK = -.04
  if case == 'change': lead.radarTrackId += 1
  if case in ('standard', 'relaxed'): controls.personality = case
  if case == 'unpaired': radar.leadTwo = lead
  if case == 'brake': cs.brakePressed = True
  if case == 'gas': cs.gasPressed = True
  if case == 'closing': lead.vRel, lead.vLead = -.75, 27.25
  if case == 'weak': lead.modelProb = .90
  if case == 'model_brake': model.action.desiredAcceleration = -.4
  if case == 'turn': model.action.desiredCurvature = .002
  if case == 'traffic': sm['frogpilotCarState'].trafficMode = True
  if case == 'stale': sm.logMonoTime['radarState'] -= 150_000_000
  original = p.mpc.prev_a.copy()
  p.update(False, sm, toggles)
  assert p.mpc.solution_status == 0
  delta = p.mpc.params[:, 3] - original
  if case == 'clear':
    assert 0. < max(delta) <= .015001
    assert min(delta) >= 0.
    assert not delta[0] and not np.any(delta[lp.T_IDXS_MPC >= 2.])
    speed = p.mpc.x0[1]
    assert max(-p.mpc.yref[:, 0] * (speed + 10.)) <= moving_lead_comfort_reduction(lead, speed, 1.) + 1e-5
  else:
    np.testing.assert_array_equal(delta, 0.)


@pytest.mark.parametrize('case', ['coasting', 'no_advance', 'advancing', 'cut', 'slowing', 'standard', 'relaxed'])
def test_freeway_unchanged_positive_plan_preserves_moving_reference(tmp_path, monkeypatch, case):
  p, sm, toggles = freeway_case(tmp_path)
  lead = sm['radarState'].leadOne
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 32.8, 28., 0., .05
  sm['carState'].aEgo = .05
  if case in ('standard', 'relaxed'):
    sm['controlsState'].personality = case
  monkeypatch.setattr(lp, 'time', SimpleNamespace(monotonic_ns=lambda: 1_055_000_000))
  for frame in range(2):
    sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000 + frame*50_000_000)
    p.a_desired = 0. if case == 'coasting' else .05
    p.mpc.prev_a[:] = .01 if case == 'advancing' else .05
    if case == 'cut': lead.radarTrackId += 1
    if case == 'slowing': lead.aLeadK = -.5
    original = p.mpc.prev_a.copy()
    p.update(False, sm, toggles)
    assert p.mpc.solution_status == 0
    speed = p.mpc.x0[1]
    base = moving_lead_comfort_reduction(lead, speed, 1.)
    adjusted = max(-p.mpc.yref[:, 0] * (speed + 10.))
    assert bool(adjusted > base + 1e-5) == (frame == 1 and case in ('coasting', 'no_advance'))
    assert bool(np.any(p.mpc.params[:, 3] > original)) == (frame == 1 and case == 'advancing')


@pytest.mark.parametrize('case', ['clear', 'close', 'slower', 'braking', 'stale', 'cut', 'curve', 'model', 'radar'])
def test_opening_sport_limit_requires_two_consistent_radar_frames(case):
  from openpilot.selfdrive.frogpilot.controls.lib.frogpilot_acceleration import FrogPilotAcceleration, get_max_accel_sport

  fp = SimpleNamespace(v_cruise=37., frogpilot_following=SimpleNamespace(following_lead=False))
  accel = FrogPilotAcceleration(fp)
  flags = SimpleNamespace(acceleration_profile=2, deceleration_profile=0, map_acceleration=False,
                          human_acceleration=True, map_deceleration=False, ragepilot_responsive_takeoff=True)
  fc = SimpleNamespace(ecoGear=False, sportGear=False, forceCoast=False)
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=23, dRel=55., yRel=0., vLead=30.,
                         vRel=2., aLeadK=.4, modelProb=.99)
  radar = SimpleNamespace(leadOne=lead, leadTwo=SimpleNamespace(status=False), radarErrors=[], mdMonoTime=1_000_000_000)
  model = SimpleNamespace(meta=SimpleNamespace(turnDirection='none'),
                          action=SimpleNamespace(desiredAcceleration=.4, desiredCurvature=.0001))
  base = get_max_accel_sport(28.)
  accel.update(fc, 28., flags, opening=(radar, model))
  assert accel.max_accel == base
  radar.mdMonoTime += 0 if case == 'stale' else 50_000_000
  if case == 'cut': lead.radarTrackId += 1
  if case == 'close': lead.dRel = 17.
  if case == 'slower': lead.vLead, lead.vRel = 27., -1.
  if case == 'braking': lead.aLeadK = -.3
  if case == 'curve': model.action.desiredCurvature = -.002
  if case == 'model': model.action.desiredAcceleration = -.1
  if case == 'radar': radar.radarErrors = ['fault']
  accel.update(fc, 28., flags, opening=(radar, model))
  assert (accel.max_accel > base) == (case == 'clear')
  accel.update(fc, 28., flags)
  assert accel.max_accel == base


def test_rolling_surplus_uses_limiting_lead_and_full_closing_distance():
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=2, dRel=39., yRel=.1, vLead=29.,
                         vRel=0., aLeadK=0., modelProb=.99)
  other = SimpleNamespace(**vars(lead))
  assert lp.rolling_surplus((lead, other), 29., 1., .1, 0., .05) == (4., 0.)
  other.dRel = 17.
  assert lp.rolling_surplus((lead, other), 29., 1., .1, 0., .05) == (0., 0.)
  other.dRel, other.vLead, other.vRel = 36., 28.8, -.2
  assert lp.rolling_surplus((lead, other), 29., 1., .1, 0., .05) == (0., 0.)
  lead.dRel, lead.vLead, lead.vRel = 18., 9., .5
  assert lp.rolling_surplus((lead,), 8.5, 1., -1.8, -2., -1.) == (0., 1.)
  lead.aLeadK = -2.
  assert lp.rolling_surplus((lead,), 8.5, 1., -1.8, -2., -1.) == (0., 0.)
