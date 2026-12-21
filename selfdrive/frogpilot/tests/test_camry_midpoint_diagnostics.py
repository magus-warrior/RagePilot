"""Explain lost lane history at controller cadence and preserve the earlier decision."""
import json
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.frogpilot.diagnostics import recovery_snapshot
from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import camry_packet, enabled_inputs, model, observation, strong_step
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery, PathRecovery


def midpoint(i, side=1., **kwargs):
  obs = observation(i*.05, speed=15., lane_offset=side*.22, path_bias=-side*.19, lane_width=3.2, midpoint=True,
                    track_lane=True, path_consistent=True, verified_frame=True, early_allowed=True)
  return replace(obs, **kwargs)


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('cause', ['frame_count', 'frame_span', 'verified_return', 'window_ready', 'feedback_pause',
                                   'independent_history', 'heading_return'])
def test_midpoint_decision_and_release_detail(side, cause):
  r = PathRecovery(60)
  for i in range(7):
    assert r.update(midpoint(i, side))[0] == 0.
  changes = {'frame_count': dict(confidence=.89), 'frame_span': dict(model_time=.349),
             'verified_return': dict(verified_frame=False), 'feedback_pause': dict(evidence_only=True),
             'independent_history': dict(confidence=.89, measured_midpoint=True),
             'heading_return': dict(lane_slope=-side*.01)}
  trim, state = r.update(midpoint(7, side, **changes.get(cause, {})))
  detail = r.midpoint_check
  assert detail['check'] == cause and detail['frames'] == 8
  assert detail['need_frames'] == (13 if cause in ('frame_count', 'independent_history') else 8)
  if cause == 'heading_return':
    assert detail['heading_return_m'] == pytest.approx(.225)
    assert state == 'waiting_for_path_bias' and r.confirmed
  if cause in ('window_ready', 'independent_history'):
    assert trim*side > 0.
  else:
    assert trim == 0.
  assert r.update(midpoint(8, side, override=True))[0] == 0.
  assert r.midpoint_check is None and detail['check'] == cause


@pytest.mark.parametrize('cause', ['skipped_frame', 'frame_timing', 'width_jump', 'offset_jump', 'width_history'])
def test_distinct_causes_of_history_loss(cause):
  r = PathRecovery(60)
  for i in range(17):
    w = 3.19 if i < 10 else 3.15
    r.update(midpoint(i, confidence=.83, lane_width=w))
  changes = {'skipped_frame': dict(frame=18), 'frame_timing': dict(now=.91, model_time=.91), 'width_jump': dict(lane_width=3.35),
             'offset_jump': dict(lane_offset=.32), 'width_history': dict(lane_width=3.08)}
  trim, state = r.update(midpoint(17, confidence=.83, **changes[cause]))
  assert trim == 0. and state == 'confirming'
  detail = r.midpoint_check
  assert detail['frames'] == 1 and detail['loss'] == cause
  if cause == 'width_history':
    assert (detail['prior_width_m'], detail['tolerance_m'], detail['recent_frames']) == (3.19, .10, 8)
  else:
    assert 'prior_width_m' not in detail


@pytest.mark.parametrize('side', [-1, 1])
def test_short_confirmation_loss_and_new_run_kept_separate(side):
  r = ModelPathRecovery()
  m = model(offset=.21*side, path_bias=-side*.18)
  for i in range(90):
    m.laneLineProbs[1] = .90119 if i//5 == 10 else .89268
    paired_step(r, m, i, lane_first=True)
  loss = r.status['centering_last_midpoint_loss']
  assert loss['reason'] == 'longer_window'
  assert (loss['need_before'], loss['need_after'], loss['prior_confidence'], loss['confidence']) == (8, 13, .90119, .89268)
  assert (loss['before'], loss['after']) == (11, 12)
  end = r.status['centering_last_run']
  assert end['ticks'] == 5 and end['reason'] == 'confirming'
  assert (end['midpoint_check']['frames'], end['midpoint_check']['need_frames']) == (12, 13)
  assert r.status['centering_midpoint_check']['frames'] > 13 and r.status['path_recovery_active']
  payload = dict(r.status, published_at_unix=50.)
  mem = {'ToadPilotSteeringStatus': json.dumps(payload, allow_nan=False)}
  sample = recovery_snapshot(mem, 50.5)
  assert sample['last_run'] == end and sample['last_midpoint_loss'] == loss
  assert sample['midpoint_check'] == r.status['centering_midpoint_check']
  assert recovery_snapshot(mem, 51.3) is None
  for key in ('centering_midpoint_check', 'centering_last_midpoint_loss'):
    del payload[key]
  legacy = recovery_snapshot({'ToadPilotSteeringStatus': json.dumps(payload)}, 50.5)
  assert legacy['midpoint_check'] is None and legacy['last_midpoint_loss'] is None


@pytest.mark.parametrize('side', [-1, 1])
def test_far_width_disqualifies_lane_even_with_good_near_width(side):
  r = ModelPathRecovery()
  for i in range(35):
    m = model(offset=side*.18, path_bias=-side*.14)
    for line, sign in zip(m.laneLines[1:3], (-1., 1.)):
      line.y = [side*.18 - .04 + sign*.5*(2.67 if i//5 == 3 and d >= 12. else 2.71) for d in line.x]
    paired_step(r, m, i, lane_first=True, speed=12.5)
  loss = r.status['centering_last_midpoint_loss']
  assert loss['reason'] == 'midpoint_exit' and loss['frame'] == 3
  assert (loss['width_m'], loss['min_width_m'], loss['max_width_m']) == (2.71, 2.67, 2.71)
  assert r.status['centering_reference'] == 'midpoint'
  assert r.status['centering_midpoint_check']['frames'] == 3 and not r.status['path_recovery_active']


def test_loss_after_pending_step_is_attributed_to_steering_only_with_fresh_return():
  r = ModelPathRecovery()
  m = model(offset=.22, path_bias=-.18)
  for i in range(105):
    paired_step(r, m, i, lane_first=True)
  assert r.recovery.trim
  f = r.feedback
  f.latest = (f.latest[0], 165.314/1500.)
  now = 10.005 + 105*.01
  blocked, paired, _ = f.check(camry_packet(150), now-.004, now, True, True)
  assert blocked and paired and f.blocked_by == 'pending_step'
  assert strong_step(r, m, 105, lane_first=True, limited=blocked, matched_output=paired) == 0.
  end = r.status['centering_last_run']
  assert (end['pending_can'], end['pending_raw_can'], end['returned_can']) == (165, 165.314, 150)
  assert end['midpoint_check']['check'] == 'feedback_pause'
  f.record(now+.001, .04, True)
  now += .01
  output = camry_packet(140)
  output.toadPilotHighTorqueTargetCan = 65
  blocked, paired, _ = f.check(output, now-.004, now, True, True)
  assert blocked and not paired
  assert strong_step(r, m, 106, lane_first=True, limited=blocked, matched_output=paired) == 0.
  assert r.status['centering_last_midpoint_loss']['reason'] == 'target_error'
  assert r.status['centering_last_run'] == end and r.status['centering_midpoint_check'] is None


@pytest.mark.parametrize('speed', [3.5, 6.3, 15.])
@pytest.mark.parametrize('veto', ['left', 'right', 'both', 'junction', 'location', 'gas', 'missing'])
def test_midpoint_loss_records_inputs_only_at_exit(monkeypatch, speed, veto):
  from openpilot.selfdrive.controls import controlsd

  class State(dict):
    def all_checks(self, service_list):
      return True

  ctrl = controlsd.Controls.__new__(controlsd.Controls)
  ctrl.CP, ctrl.LaC, ctrl.frogpilot_toggles = enabled_inputs()
  r = ctrl.starpilot_path_recovery = ModelPathRecovery()
  ctrl.steer_limited = False
  ctrl.sm = State(carOutput=NS(actuatorsOutput=camry_packet(150)), liveCalibration=NS(calStatus='calibrated'),
                  liveLocationKalman=NS(inputsOK=True, sensorsOK=True, posenetOK=True, deviceStable=True))
  cs = NS(vEgo=speed, canValid=True, steeringPressed=False, steeringTorque=0., gearShifter='drive',
          leftBlinker=False, rightBlinker=False, brakePressed=False, standstill=False)
  m = model(offset=.28, path_bias=-.22)
  m.action = NS(desiredCurvature=0.)
  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: now))
  for i in range(105):
    now = 30. + i*.01
    m.frameId = i//5
    event = i == 100
    cs.leftBlindspot = event and veto in ('left', 'both')
    cs.rightBlindspot = event and veto in ('right', 'both')
    cs.gasPressed = event and veto == 'gas'
    ctrl.camry_driver_time = None if event and veto == 'missing' else now-.003
    ctrl.no_junction_until = now if event and veto in ('both', 'junction') else now+1.
    ctrl.sm.logMonoTime = dict(modelV2=round((29.995+m.frameId*.05)*1e9), carOutput=round((now-.004)*1e9),
                               liveCalibration=round((now-.2)*1e9), liveLocationKalman=round((now-.02)*1e9))
    if event and veto == 'location':
      ctrl.sm.logMonoTime['liveLocationKalman'] = 0
    request = ctrl._camry_path_curvature(cs, m, lateral_active=True)
    r.feedback.record(now+.001, .1, True)
    if i == 99:
      assert request > 0. and r.status['centering_reference'] == 'midpoint'
    if event:
      if speed < 5. and veto == 'junction':
        assert request > 0. and r.last_midpoint_loss is None
        return
      if veto == 'gas' and speed >= 5.:
        # The old midpoint exits while the model path can independently start.
        assert r.status['centering_reference'] == 'model'
        assert request == pytest.approx(min(PathRecovery.CURVATURE_RATE, PathRecovery.LAT_ACCEL_RATE/speed**2)*.01)
      else:
        assert request == 0.
      original = json.loads(json.dumps(r.last_midpoint_loss, allow_nan=False))

  mem = {'ToadPilotSteeringStatus': json.dumps(dict(r.status, published_at_unix=50.), allow_nan=False)}
  loss = recovery_snapshot(mem, 50.1)['last_midpoint_loss']
  assert loss == original and loss['mono'] == 31. and loss['frame'] == 20
  inputs = loss['inputs']
  assert inputs['valid'] == (veto != 'missing')
  assert inputs['junction_clear'] == (veto not in ('both', 'junction'))
  assert inputs['clearance_allowed'] == (veto == 'gas' and speed >= 5.)
  assert not inputs['traffic_centering']
  if veto == 'missing':
    assert 'left_blindspot' not in inputs and 'speed_mps' not in inputs
  else:
    assert inputs['speed_mps'] == speed
    assert inputs['left_blindspot'] == (veto in ('left', 'both'))
    assert inputs['right_blindspot'] == (veto in ('right', 'both'))
    assert inputs['gas_pressed'] == (veto == 'gas')
  expected = False if veto == 'location' else True if veto == 'gas' and speed >= 5. else None
  assert inputs['localizer_ready'] is expected
