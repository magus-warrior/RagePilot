"""Camry regression cases for ordinary lanes, wide-lane cues and paired radar."""
from types import SimpleNamespace

import numpy as np
import pytest

from cereal import messaging
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import SteeringRebound
from openpilot.selfdrive.frogpilot.diagnostics import user_flag_time
from openpilot.selfdrive.frogpilot.tests.test_camry_freeway_following import freeway_case, Publisher
from openpilot.selfdrive.frogpilot.tests.test_camry_pickup import pickup_inputs
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import camry_packet, model, strong_step
from openpilot.selfdrive.frogpilot.tests.test_wide_lane import measured_lane, scene, step
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery


def paired_step(r, m, i, *, error=0, valid=True, blocked=False, **changes):
  now = 10.005 + i*.01
  output = camry_packet(150)
  output.toadPilotHighTorqueTargetCan += error
  limited, paired, _ = r.feedback.check(output, now-.004, now, valid, False)
  result = strong_step(r, m, i, limited=blocked or limited, matched_output=paired, **changes)
  r.feedback.record(now+.001, .1, True)
  return result


@pytest.mark.parametrize('side', [-1, 1])
def test_late_paired_feedback_needs_full_bias_history_and_cannot_restart_same_frame(side):
  r, m = ModelPathRecovery(), model(offset=.27*side, path_bias=-.22*side)
  for i in range(101):
    value = paired_step(r, m, i, error=60 if i == 84 else 0, blocked=i == 100)
    if i >= 84:
      assert value == 0.
  assert r.persistent_lane.frames == 21
  assert 0. < side*paired_step(r, m, 101)*15**2 <= .000451
  assert r.status['persistent_lane_ticks'] == 1
  assert not paired_step(r, m, 102, blocked=True)
  assert not paired_step(r, m, 103)
  assert not paired_step(r, m, 104)
  assert side*paired_step(r, m, 105) > 0.


@pytest.mark.parametrize('veto', ['inactive', 'override', 'stale', 'disabled', 'blind', 'signal', 'weak', 'jump', 'side',
                                  'fast', 'repeat', 'invalid', 'late_error', 'limited', 'inexact', 'unpaired', 'lane_change'])
def test_persistent_lane_confirmation_vetoes(veto):
  r, m = ModelPathRecovery(), model(offset=.27, path_bias=-.22)
  for i in range(102):
    args = dict(error=60 if i == 84 else 0)
    if i == 95:
      if veto == 'inactive': args['active'] = False
      if veto == 'disabled': args['enabled'] = False
      if veto == 'override': args['override'] = True
      if veto == 'stale': args['model_time'] = 10.
      if veto == 'blind': args['clearance_allowed'] = False
      if veto == 'signal': args['blinker'] = True
      if veto == 'weak': m.laneLineProbs[1] = .75
      if veto == 'jump': m = model(offset=.39, path_bias=-.35)
      if veto == 'side': m = model(offset=-.27, path_bias=.22)
      if veto == 'fast': args['speed'] = 36.
      if veto == 'invalid': args['valid'] = False
      if veto == 'late_error': args['error'] = 60
      if veto == 'lane_change': m.meta.laneChangeState = 'laneChangeStarting'
      if veto == 'repeat': r.feedback.output_time = 10.005 + i*.01 - .004
    if i >= 100:
      m = model(offset=.27, path_bias=-.22)
      if veto == 'limited': args['blocked'] = True
      if veto == 'inexact': args['error'] = 1
      if veto == 'unpaired': args['error'] = 20
    value = paired_step(r, m, i, **args)
    if i >= 84:
      assert value == 0.
  assert r.persistent_ticks == 0


@pytest.mark.parametrize('side', [-1, 1])
def test_wide_lane_neutral_noise_and_true_crossing(side):
  r, m = measured_lane(), scene(0)
  m.position.y[2] += .01
  m.position.y[4] -= .01
  for i in range(140):
    step(r, m, i, side*75. if 80 <= i < 97 else 0.)
    if i == 70:
      assert r.wide.cue == 'choose' and not r.wide.side
  assert r.wide.side == side
  m.position.y[2] += .06
  assert not step(r, m, 140)
  assert not r.wide.side
  assert r.status['wide_lane_last_end']['side'] == ('left' if side > 0 else 'right')
  assert r.status['wide_lane_target_left_m'] == 0.


@pytest.mark.parametrize('side', [-1, 1])
def test_torque_rebound_leaves_ramps_reductions_and_sign_changes_intact(side):
  f = SteeringRebound()
  raw = [.20, .18, .20, .21, .20, .16, .20, 0., -.2, -.18, .2, .19, .20]
  out = [side*f.update(side*x, i != 11) for i, x in enumerate(raw)]
  assert out == pytest.approx([.20, .18, .195, *raw[3:]])
  assert all(abs(y) <= abs(x) and abs(y-x) < .005001 and x*y >= 0. for x, y in zip(raw, out))


@pytest.mark.parametrize('case', ['angle', 'curve', 'model', 'distance'])
def test_pickup_tapers_inside_existing_limits(tmp_path, case):
  _, sm, flags = pickup_inputs(tmp_path)
  angle = 5.5 if case == 'angle' else 0.
  if case == 'curve': sm['modelV2'].action.desiredCurvature = -.00175
  if case == 'model': sm['modelV2'].action.desiredAcceleration = 1.125
  if case == 'distance': sm['radarState'].leadTwo.dRel = 13.5
  assert lp.camry_pickup_allowance(sm, flags, 5., 22., angle, 1_010_000_000) == pytest.approx(.15)


@pytest.mark.parametrize('case', ['red', 'model', 'throttle'])
def test_hold_waits_for_three_clear_frames_after_stop_cue(tmp_path, monkeypatch, case):
  p, sm, toggles = freeway_case(tmp_path)
  toggles.conditional_experimental_mode = True
  toggles.toadpilot_modern_longitudinal = False
  cs, controls, action = sm['carState'], sm['controlsState'], sm['modelV2'].action
  cs.vEgo, cs.standstill = 0., True
  sm['radarState'].leadOne.status = False
  controls.enabled = True
  p.update(False, sm, toggles)
  pm = Publisher()
  original = messaging.new_message

  def stamped(service):
    msg = original(service)
    msg.logMonoTime = sm.logMonoTime['modelV2'] + 5_000_000
    return msg

  monkeypatch.setattr(lp.messaging, 'new_message', stamped)
  for i in range(7):
    sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000 + i*50_000_000)
    controls.experimentalMode = i == 0
    sm['frogpilotPlan'].redLight = case == 'red' and i <= 3
    action.longitudinalValid = True
    action.shouldStop = i == 0 or (case == 'model' and i <= 3)
    action.desiredAcceleration = -.3 if action.shouldStop else .68
    p.allow_throttle = case != 'throttle' or i > 3
    result = (-.3, True) if i == 0 else (.68, False)
    monkeypatch.setattr(lp, 'get_accel_from_plan', lambda *args, result=result, **kwargs: result)
    p.publish(False, False, sm, pm, toggles)
    plan = pm.message.longitudinalPlan
    assert pm.message.valid and plan.processingDelay == pytest.approx(.005)
    assert plan.shouldStop == (i < 6)
    if 0 < i < 6:
      assert not plan.allowThrottle and plan.aTarget <= 0.
    if i == 6:
      assert plan.allowThrottle and plan.aTarget == pytest.approx(.68)


@pytest.mark.parametrize('case', ['opening', 'closing', 'braking', 'near', 'weak', 'slow_model', 'other', 'track', 'stale', 'turn',
                                  'age', 'negative', 'flat', 'curve', 'steering', 'old_brake', 'ramp_down',
                                  'off_lane', 'coast', 'inconsistent', 'override', 'traffic', 'standard', 'relaxed'])
def test_advance_needs_existing_ramp_and_paired_aggressive_radar(tmp_path, monkeypatch, case):
  monkeypatch.setattr(lp, 'time', SimpleNamespace(monotonic_ns=lambda: 1_055_000_000))
  p, sm, toggles = freeway_case(tmp_path)
  radar, controls, model = sm['radarState'], sm['controlsState'], sm['modelV2']
  lead = radar.leadOne
  lead.vLead, lead.vRel, lead.dRel = 29.5, 1.5, 37.
  p.update(False, sm, toggles)
  assert p.mpc.yref[0, 0] == pytest.approx(0.)
  sm.logMonoTime = dict.fromkeys(sm, 1_050_000_000)
  if case == 'closing': lead.vLead, lead.vRel = 26.5, -1.5
  if case == 'braking': lead.aLeadK = -.5
  if case == 'near': lead.dRel = 33.
  if case == 'weak': lead.modelProb = .7
  if case == 'slow_model': model.action.desiredAcceleration = -.1
  if case == 'other':
    other = radar.leadTwo
    other.status = other.radar = True
    other.radarTrackId, other.dRel, other.vLead, other.modelProb = 23, 36., 26., 1.
  if case == 'track': lead.radarTrackId += 1
  if case == 'stale': sm.logMonoTime['radarState'] -= 50_000_000
  if case == 'turn': model.meta.turnDirection = 'turnLeft'
  if case == 'age': sm.logMonoTime['frogpilotPlan'] -= 150_000_000
  if case == 'curve': model.action.desiredCurvature = -.002
  if case == 'steering': sm['carState'].steeringPressed = True
  if case == 'off_lane': lead.yRel = 1.2
  if case == 'coast': sm['frogpilotCarState'].forceCoast = True
  if case == 'inconsistent': lead.vRel = -.1
  if case == 'override': sm['carState'].gasPressed = True
  if case == 'traffic': sm['frogpilotPlan'].trafficModeBlend = 1.
  if case in ('standard', 'relaxed'): controls.personality = case
  history = np.minimum(lp.T_IDXS_MPC*.6, 1.)
  if case == 'old_brake': history[3] = -.1
  if case == 'ramp_down': history = history[::-1]
  if case == 'flat': history[:] = .5
  p.mpc.prev_a = history.copy()
  p.a_desired = -.1 if case == 'negative' else 0.
  p.update(False, sm, toggles)
  assert p.mpc.solution_status == 0
  np.testing.assert_allclose(p.mpc.params[:, 4], 1.)
  applied = p.mpc.params[:, 3]
  if case == 'opening':
    assert applied[0] == history[0]
    assert applied[1] == pytest.approx(history[1] + .025)
    assert np.all(applied >= history) and np.max(applied - history) <= .025001
    assert applied.max() == history.max()
  else:
    np.testing.assert_allclose(applied, history)


def test_only_record_fresh_valid_event_once():
  sm = SimpleNamespace(updated={'userFlag': True}, valid={'userFlag': True}, logMonoTime={'userFlag': 10_000_000_000})
  assert user_flag_time(sm, 10.05) == 10_000_000_000
  assert user_flag_time(sm, 10.51) is None
  assert user_flag_time(sm, 9.99) is None
  sm.updated['userFlag'] = False
  assert user_flag_time(sm, 10.1) is None
  sm.updated['userFlag'], sm.valid['userFlag'] = True, False
  assert user_flag_time(sm, 10.1) is None
