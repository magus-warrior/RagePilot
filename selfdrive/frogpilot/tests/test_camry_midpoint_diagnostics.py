"""Explain lost lane history at controller cadence and preserve the earlier decision."""
import json
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.frogpilot.diagnostics import recovery_snapshot
from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import (camry_packet, city_limits, enabled_inputs, model,
                                                                              observation, strong_step)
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


@pytest.mark.parametrize('speed', [3.5, 6.3, 15., 29.])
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
      if speed >= 5. and veto in ('left', 'right'):
        assert request > 0. and r.last_midpoint_loss is None
        assert r.status['centering_reference'] == 'midpoint' and r.status['centering_midpoint_check']['side_warning']
        assert r.status['wide_lane_side'] is None and not r.status['one_line_request_ticks']
        return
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


def approach_release(side, *, speed=9., offset=.16, ticks=99, weak_at=None, **changes):
  r = ModelPathRecovery()
  m = model(offset=side*offset, path_bias=-side*.13)
  for i in range(ticks+1):
    m.laneLineProbs[1] = .89 if weak_at == i//5 else .96
    paired_step(r, m, i, speed=speed, lane_first=True, **(changes if i == ticks else {}))
  return r, m


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('previous, requested, expected', [
  (237, 194, 212), (68, 35, 43), (150, 124, 125), (150, 105, 125),
  (150, 125, 125), (150, 104, 104), (150, 169, 169), (35, 0, 0), (28, -3, -3),
])
def test_approach_release_matches_the_same_toyota_step(side, previous, requested, expected):
  from openpilot.selfdrive.car import apply_meas_steer_torque_limits

  r, _ = approach_release(side)
  assert r.slow_release_ready and not r.city_ready
  limits = city_limits()
  r.feedback.latest = (r.feedback.latest[0], side*previous/1500.)
  r.feedback.returned_can = side*previous
  initial = r.recovery.trim
  req = side*requested/1500.
  result = r.pace_city_request(req, 0., limits)
  assert round(result*1500.) == side*expected
  assert r.pace_city_request(req, 0., limits) == req
  assert not r.recovery.city_paced
  if requested == expected:
    assert r.recovery.release_cap is None and not r.slow_release_ticks
  else:
    assert r.slow_release_ticks == 1
    assert apply_meas_steer_torque_limits(side*requested, side*previous, 0., limits) == side*expected
    assert r.recovery.release_cap == pytest.approx((.5*abs(initial), r.feedback.checked_at+1.))


@pytest.mark.parametrize('changes', [
  dict(speed=4.99), dict(speed=12.), dict(offset=.21), dict(ticks=39), dict(weak_at=15),
  dict(weak_at=19), dict(blocked=True), dict(error=1), dict(clearance_allowed=False),
  dict(blinker=True), dict(override=True), dict(active=False), dict(valid=False),
  dict(curvature=.002), dict(model_valid=False),
])
def test_approach_release_requires_current_evidence(changes):
  r, _ = approach_release(1, **changes)
  assert not r.slow_release_ready
  if not r.city_ready:
    assert r.pace_city_request(115/1500., 0., city_limits()) == 115/1500.
  assert not r.slow_release_ticks


@pytest.mark.parametrize('miss', [False, True])
def test_approach_release_needs_exact_next_return_and_drops_on_override(miss):
  r, m = approach_release(1)
  f = r.feedback
  # The first return still acknowledges the earlier request. The matched
  # release must be on the next return, including a one-unit discrepancy.
  req = r.pace_city_request(115/1500., 0., city_limits())
  assert round(req*1500) == 125
  f.latest = (f.latest[0], req)
  ceiling = r.recovery.release_cap
  for i, returned in ((100, 150), (101, 126 if miss else 125)):
    now = 10.005+i*.01
    blocked, paired, aligned = f.check(camry_packet(returned), now-.004, now, True, i == 100)
    trim = strong_step(r, m, i, speed=9., lane_first=True, limited=blocked, matched_output=paired)
    if i == 100:
      assert aligned and not blocked and f.pending_release is not None
      assert trim > 0 and r.recovery.release_cap == ceiling
      f.record(now+.001, req, True)
  assert f.release_checks == 1 and f.release_misses == int(miss)
  if miss:
    assert blocked and not trim and r.recovery.release_cap is None
  else:
    assert not blocked and trim > 0
    assert not strong_step(r, m, 102, speed=9., lane_first=True, override=True)
    assert r.recovery.release_cap is None


def test_approach_release_cannot_extend_or_compound_a_cap():
  r, _ = approach_release(1)
  r.pace_city_request(115/1500., 0., city_limits())
  cap = r.recovery.release_cap
  r.slow_release_ready = True
  r.feedback.checked_at += .01
  r.pace_city_request(115/1500., 0., city_limits())
  assert r.recovery.release_cap == cap and r.slow_release_ticks == 2
  for i in range(100, 201):
    now = 10.005 + i*.01
    obs = observation(now, speed=9., lane_offset=.16, path_bias=-.13, lane_width=3.3, midpoint=True,
                      track_lane=True, path_consistent=True, verified_frame=True, early_allowed=True,
                      model_time=10.+i//5*.05, frame=i//5)
    previous = r.recovery.trim
    trim, _ = r.recovery.update(obs)
    if i == 100:
      assert cap[0] < trim < previous
    if i == 198:
      assert trim == pytest.approx(cap[0])
  assert r.recovery.release_cap is None and r.recovery.trim > cap[0]


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['toward', 'no_feedback', 'unreachable', 'motor', 'missing_time'])
def test_approach_release_never_paces_inward_torque_or_unverified_packets(side, case):
  r, _ = approach_release(side)
  f = r.feedback
  direction = -side if case == 'toward' else side
  previous = 410 if case == 'motor' else 237
  f.latest = (f.latest[0], direction*previous/1500.)
  f.returned_can = direction*(200 if case == 'unreachable' else previous)
  if case == 'no_feedback':
    f.returned_can = None
  if case == 'missing_time':
    f.checked_at = None
  raw = direction*(previous-43)/1500.
  assert r.pace_city_request(raw, -direction*500. if case == 'motor' else 0., city_limits()) == raw
  assert r.recovery.release_cap is None and not r.slow_release_ticks


def test_release_counter_survives_a_midpoint_exit_in_diagnostics():
  r, m = approach_release(1)
  assert round(1500*r.pace_city_request(115/1500., 0., city_limits())) == 125
  assert strong_step(r, m, 100, speed=9., lane_first=True, clearance_allowed=False) == 0.
  mem = {'ToadPilotSteeringStatus': json.dumps(dict(r.status, published_at_unix=50.), allow_nan=False)}
  assert recovery_snapshot(mem, 50.1)['slow_release_ticks'] == 1
  assert r.recovery.release_cap is None


@pytest.mark.parametrize('side', [-1., 1.])
def test_midpoint_response_uses_original_camera_pair_when_the_other_line_moves(side):
  r = ModelPathRecovery()
  m = model(offset=.18*side, path_bias=-.15*side)
  for i in range(336):
    if i == 65:
      # A change in one line moves the fitted midpoint by half as much.
      far = m.laneLines[2 if side > 0 else 1]
      far.y = [y + .08*side for y in far.y]
    if i == 200:
      m = model(offset=.11*side, path_bias=-.12*side)
    paired_step(r, m, i, lane_first=True, speed=7., override=i==180, active=i<65)
    if i < 335:
      assert not r.status['centering_responses']
  result, = r.status['centering_responses']
  end = r.status['centering_last_run']
  assert result['count'] == end['count'] == 1 and result['start'] == end['start']
  assert result['ticks'] == 30 and result['peak_mps2'] == end['peak_mps2']
  initial, exit_lane = result['initial'], result['end']
  assert (initial['frame'], exit_lane['frame']) == (7, 13)
  assert initial['left_m'] == pytest.approx(.18*side)
  assert exit_lane['left_m'] == pytest.approx(.22*side)
  near, far = ('left_y_m', 'right_y_m') if side > 0 else ('right_y_m', 'left_y_m')
  assert exit_lane[near] == initial[near]
  assert exit_lane[far] - initial[far] == pytest.approx(.08*side)
  one, three = result['after_1s'], result['after_3s']
  assert one['mono'] == pytest.approx(result['start'] + 1.)
  assert one['lane']['frame'] == 27 and one['lane']['left_m'] == exit_lane['left_m']
  assert three['lane']['frame'] == 67 and three['lane']['left_m'] == pytest.approx(.11*side)
  assert not one['driver'] and three['driver'] and one['inactive'] and not three['wide']
  assert not three['gap'] and not three['later_runs']
  mem = {'ToadPilotSteeringStatus': json.dumps(dict(r.status, published_at_unix=50.), allow_nan=False)}
  assert recovery_snapshot(mem, 50.1)['responses'] == [result]
  assert recovery_snapshot(mem, 51.3) is None


@pytest.mark.parametrize('invalid', ['stale', 'weak', 'missing', 'skip', 'repeated'])
def test_midpoint_response_does_not_borrow_another_frame(invalid):
  r, m = ModelPathRecovery(), model(offset=.19, path_bias=-.17)
  for i in range(336):
    change = {}
    if invalid == 'skip' and 135 <= i < 145:
      continue
    if i == 135:
      if invalid == 'stale':
        change['model_time'] = 10.
      elif invalid == 'missing':
        change['model_valid'] = False
      elif invalid == 'weak':
        m.laneLineProbs[1] = .4
      elif invalid == 'repeated':
        change['model_time'] = 11.30
    else:
      m.laneLineProbs[1] = .95
    paired_step(r, m, i, lane_first=True, speed=7., active=i<65, **change)
  result, = r.status['centering_responses']
  assert result['after_1s']['lane'] is None and result['after_1s']['gap']
  assert result['after_3s']['lane']['frame'] == 67 and result['after_3s']['gap']


def test_midpoint_response_overlapping_runs_preserve_identifiers_and_interruptions():
  r, m = ModelPathRecovery(), model(offset=.24, path_bias=-.21)
  seen = {}
  for i in range(535):
    paired_step(r, m, i, lane_first=True, speed=7., active=i<178, blocked=i in (51, 80), override=i==175)
    if i == 400:
      for result in r.status['centering_responses']:
        seen[result['count']] = result
  assert sorted(seen) == [1, 2, 3]
  assert not seen[1]['after_1s']['driver'] and seen[1]['after_3s']['driver']
  assert seen[1]['after_1s']['later_runs'] == 2
  assert seen[1]['reason'] == 'limited_feedback'
  assert seen[3]['after_3s']['later_runs'] == 0
  assert seen[3]['initial']['model_time'] > seen[1]['initial']['model_time']
  assert not r.status['centering_responses']


def test_midpoint_response_requires_midpoint_and_clock_continuity():
  r, m = ModelPathRecovery(), model(offset=.19, path_bias=-.17)
  for i in range(401):
    paired_step(r, m, i, lane_first=False, speed=7.)
  assert not r.responses.one and not r.responses.three and not r.responses.recent
  for i in range(401, 571):
    paired_step(r, m, i, lane_first=True, speed=7., blocked=i==401)
  assert r.responses.three
  paired_step(r, m, 0, lane_first=True, speed=7.)
  assert not r.responses.one and not r.responses.three and not r.responses.recent


def test_midpoint_response_reports_only_the_observed_clearance_loss_and_wide_selection():
  from openpilot.selfdrive.toad_modeld.path_recovery import MidpointResponses, lane_geometry
  monitor = MidpointResponses()
  g = lane_geometry(model(), 7.)
  for i in range(301):
    now = 10. + i*.01
    result = monitor.update(now, i//5, 10. + i//5*.05, g, True, start=i==0, ended=None, runs=1,
                            driver=False, wide=i==171, active=True, clearance=i!=23, speed=7.)
  first, last = result[0]['after_1s'], result[0]['after_3s']
  assert not first['wide'] and last['wide'] and first['clearance_lost'] and last['clearance_lost']
  assert not last['gap'] and not last['inactive'] and 'end' not in result[0]


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['ordinary', 'weak', 'ambiguous', 'signal', 'turn', 'change', 'wide', 'driver', 'inactive', 'junction'])
def test_ordinary_midpoint_with_side_warning_is_strictly_in_lane(side, case):
  r = ModelPathRecovery()
  m = model(offset=side*.28, path_bias=-side*.22)
  for i in range(125):
    alert = i >= 65
    if i == 65:
      if case == 'weak':
        m.laneLineProbs[1] = .84
      if case == 'ambiguous':
        m.laneLineStds[2] = .32
      if case == 'turn':
        m.meta.turnDirection = 'left'
      if case == 'change':
        m.meta.laneChangeState = 'laneChangeStarting'
      if case == 'wide':
        for line, sign in zip(m.laneLines[1:3], (-1, 1)):
          line.y = [y+sign*.45 for y in line.y]
    value = paired_step(r, m, i, speed=29., lane_first=True, clearance_allowed=not alert,
                        midpoint_allowed=not (alert and case == 'junction'), blinker=alert and case == 'signal',
                        active=not (alert and case == 'inactive'), override=alert and case == 'driver')
    if i == 64:
      assert side*value > 0.
    if alert:
      assert not r.status['wide_lane_side'] and not r.status['one_line_request_ticks']
      if case == 'ordinary':
        assert side*value > 0. and r.recovery.midpoint_check['side_warning']
        assert r.recovery.midpoint and r.last_midpoint_loss is None
      else:
        assert value == 0.
