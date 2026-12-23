from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.car import apply_meas_steer_torque_limits
from openpilot.selfdrive.controls import controlsd
from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import camry_packet, enabled_inputs
from openpilot.selfdrive.toad_modeld.camry_lane_reference import CamryLaneReference
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery


LIMITS = NS(STEER_DELTA_UP=15, STEER_DELTA_DOWN=25, STEER_MAX=1500, STEER_ERROR_MAX=350)


def lane(frame, offset=.20, slope=0., k=0., width=3.73, predicted=0.):
  # Include the exact near-fit and 22.5 m/s preview knots for the
  # analytical constant-curvature comparison.
  xs = sorted(set(range(41)) | {2.5, 7.5, 14.0625, 28.125})
  def line(y):
    return NS(x=xs, y=[y-.04+offset+slope*x+.5*k*x*x for x in xs])
  return NS(frameId=frame, laneLineProbs=[0., .96, .96], laneLineStds=[0., .1, .1],
            laneLines=[None, line(-width/2), line(width/2)], position=line(predicted),
            meta=NS(laneChangeState='off', turnDirection='none'), action=NS(desiredCurvature=predicted*.003))


class State(dict):
  def all_checks(self, services):
    return True


def setup():
  c = controlsd.Controls.__new__(controlsd.Controls)
  c.CP, _, c.frogpilot_toggles = enabled_inputs()
  c.LaC = controller()
  c.camry_lane = CamryLaneReference(bend_entry=True)
  c.starpilot_path_recovery = ModelPathRecovery()
  c.no_junction_until, c.steer_limited, c.lane_confidence_pct = 90., False, 60
  c.curvature = c.desired_curvature = 0.
  c.sm = State(carOutput=NS(actuatorsOutput=camry_packet(0)), liveCalibration=NS(calStatus='calibrated'),
               liveLocationKalman=NS(inputsOK=True, sensorsOK=True, posenetOK=True, deviceStable=True))
  cs = NS(vEgo=16., steeringPressed=False, steeringTorque=0., steeringTorqueEps=0., steeringAngleDeg=0.,
          steeringRateDeg=0., canValid=True, gearShifter='drive', leftBlinker=False, rightBlinker=False,
          leftBlindspot=False, rightBlindspot=False, brakePressed=False, gasPressed=False,
          standstill=False, steerFaultTemporary=False, steerFaultPermanent=False)
  return c, cs


def tick(monkeypatch, c, cs, i, m, *, active=True, returned=0, stale=False):
  now = 10.+i*.01
  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: now))
  c.camry_driver_time = now-.003
  c.sm.logMonoTime = dict(modelV2=round((9.995+i//5*.05)*1e9), carOutput=round((now-(.04 if stale else .004))*1e9),
                          liveCalibration=round((now-.2)*1e9), liveLocationKalman=round((now-.02)*1e9))
  c.sm['carOutput'].actuatorsOutput = camry_packet(returned)
  return c._camry_path_curvature(cs, m, active)


def record(c, i, request=0.):
  c.starpilot_path_recovery.feedback.record(10.001+i*.01, request, True)


@pytest.mark.parametrize('direction', [1, -1])
@pytest.mark.parametrize('speed', [12., 16., 23.])
def test_center_through_zero_and_align_heading(monkeypatch, speed, direction):
  c, cs = setup()
  cs.vEgo = speed
  for i in range(201):
    frame = i//5
    offset = direction*(.15-.005*frame)
    m = lane(frame, offset, -.1*direction/speed, predicted=-.4*direction)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if i >= 40:
      assert c.camry_lane.active
    if frame == 30:
      assert c.camry_lane.goal * direction < 0.
  assert c.camry_lane.runs == 1


@pytest.mark.parametrize('k', [0., -.00045, .00045])
def test_lane_owns_steering_through_torque_and_pacing(monkeypatch, k):
  results = []
  for sign in (-1., 1.):
    c, cs = setup()
    cs.vEgo = 22.5
    c.curvature = c.desired_curvature = k
    for i in range(51):
      m = lane(i//5, offset=0., k=k, predicted=.48*sign)
      value = tick(monkeypatch, c, cs, i, m)
      record(c, i)
    assert c.camry_lane.active and value == pytest.approx(k, abs=1e-12)
    raw, _, _ = c.LaC.update(True, cs, NS(calc_curvature=lambda *args: 0.), NS(roll=0., angleOffsetDeg=0.),
                             False, value, False, .42, None, m, None, fresh_inputs=True, centering=True, lane_reference=True)
    results.append((value, raw, c.camry_lane.finish(raw, 0., LIMITS, c.starpilot_path_recovery, c.LaC.pid, 0.)))
  assert results[0] == results[1]


@pytest.mark.parametrize('case', ['press', 'brake', 'gas', 'stale', 'fault', 'signal', 'lane_change', 'turn', 'junction',
                                  'side', 'disabled', 'weak', 'jump', 'bad_can', 'edge', 'width', 'repeated',
                                  'inactive', 'return_hold', 'bad_motor', 'hold', 'calibration', 'short_preview'])
def test_cancel_before_next_step(monkeypatch, case):
  c, cs = setup()
  for i in range(50):
    tick(monkeypatch, c, cs, i, lane(i//5))
    record(c, i)
  assert c.camry_lane.active
  m = lane(10)
  if case == 'press': cs.steeringPressed = True
  if case == 'brake': cs.brakePressed = True
  if case == 'gas': cs.gasPressed = True
  if case == 'fault': cs.steerFaultTemporary = True
  if case == 'signal': cs.leftBlinker = True
  if case == 'lane_change': m.meta.laneChangeState = 'laneChangeStarting'
  if case == 'turn': m.meta.turnDirection = 'left'
  if case == 'junction': c.no_junction_until = 0.
  if case == 'side': c.starpilot_path_recovery.wide.selected = 1
  if case == 'disabled': c.frogpilot_toggles.toadpilot_enabled = False
  if case == 'weak': m.laneLineProbs[2] = .59
  if case == 'jump': m = lane(10, offset=.04)
  if case == 'bad_can': cs.canValid = False
  if case == 'edge': m.roadEdges, m.roadEdgeStds = [m.position], [.1]
  if case == 'width': m = lane(10, width=4.1)
  if case == 'repeated': m.frameId = 9
  if case == 'return_hold': c.LaC.return_limit = .1
  if case == 'hold': c.LaC.driver_hold_frames = 3
  if case == 'bad_motor': cs.steeringTorqueEps = float('nan')
  if case == 'calibration': c.sm['liveCalibration'].calStatus = 'uncalibrated'
  if case == 'short_preview':
    for boundary in m.laneLines[1:]:
      boundary.x, boundary.y = boundary.x[:16], boundary.y[:16]
  tick(monkeypatch, c, cs, 50, m, stale=case=='stale', active=case!='inactive')
  assert not c.camry_lane.active
  if case == 'side':
    assert not c.camry_lane.frames
    record(c, 50)
    tick(monkeypatch, c, cs, 51, m)
    assert not c.camry_lane.active


@pytest.mark.parametrize('sign', [-1, 1])
def test_toyota_steps_are_recomputed_and_verified(monkeypatch, sign):
  c, cs = setup()
  r = c.starpilot_path_recovery
  requests = [0., 0.]
  returned = 0
  for i in range(113):
    cs.steeringTorqueEps = returned
    returned = apply_meas_steer_torque_limits(round(requests[-2]*1500), returned, cs.steeringTorqueEps, LIMITS)
    tick(monkeypatch, c, cs, i, lane(i//5, offset=-sign*.2), returned=returned)
    raw = sign*.3 if 45 <= i < 75 else 0.
    req = c.camry_lane.finish(raw, cs.steeringTorqueEps, LIMITS, r, c.LaC.pid, 0.)
    if i >= 45:
      assert c.camry_lane.active
      expected = min(450, (i-44)*15) if i < 75 else max(0, 450-(i-74)*25)
      assert round(req*1500) == sign*expected
    record(c, i, req)
    c.steer_limited = abs(req-returned/1500.) > .01
    requests.append(req)
  assert r.feedback.lane_checks > 30 and not r.feedback.lane_misses


def test_step_requires_acknowledgement(monkeypatch):
  c, cs = setup()
  r = c.starpilot_path_recovery
  for i in range(50):
    tick(monkeypatch, c, cs, i, lane(i//5))
    record(c, i)
  tick(monkeypatch, c, cs, 50, lane(10))
  record(c, 50, c.camry_lane.finish(-.20, 0., LIMITS, r, c.LaC.pid, 0.))
  c.steer_limited = True
  tick(monkeypatch, c, cs, 51, lane(10))
  assert c.camry_lane.active
  record(c, 51, -.02)
  tick(monkeypatch, c, cs, 52, lane(10), returned=-14)
  assert not c.camry_lane.active and r.feedback.lane_misses == 1


def test_cereal_lane_and_recorded_step(monkeypatch):
  import json
  from cereal import messaging
  from openpilot.selfdrive.frogpilot.diagnostics import recovery_snapshot

  c, cs = setup()
  m = messaging.new_message('modelV2').modelV2
  sample = lane(0, k=.00025, predicted=-.35)
  m.laneLineProbs, m.laneLineStds = sample.laneLineProbs, sample.laneLineStds
  m.init('laneLines', 4)
  for index in (1, 2):
    m.laneLines[index].x = list(map(float, sample.laneLines[index].x))
    m.laneLines[index].y = sample.laneLines[index].y
  m.position.x, m.position.y = list(map(float, sample.position.x)), sample.position.y
  m.action.desiredCurvature = -.001
  m.meta.laneChangeState, m.meta.turnDirection = 'off', 'none'
  for i in range(51):
    m.frameId = i//5
    value = tick(monkeypatch, c, cs, i, m.as_reader())
    record(c, i)
  r = c.starpilot_path_recovery
  assert c.camry_lane.active and value > 0.
  command = c.camry_lane.finish(-.1, 0., LIMITS, r, c.LaC.pid, 0.)
  data = json.dumps(dict(r.status, published_at_unix=10.5))
  snapshot = recovery_snapshot(NS(get=lambda key: data), 10.6)
  assert snapshot['reference'] == 'midpoint' and snapshot['lane_reference']['active']
  assert snapshot['midpoint_check']['step_can'] == round(1500*command)
  assert snapshot['midpoint_check']['model_mps2'] < 0. < snapshot['midpoint_check']['final_mps2']


@pytest.mark.parametrize('change,raw,expected', [
  (.01, -.20, 0.), (-.01, -.20, -.01), (.01, -14.9999/1500., .01), (-.01, .20, 0.)])
def test_freeze_only_against_actual_packet_limit(monkeypatch, change, raw, expected):
  c, cs = setup()
  for i in range(51):
    tick(monkeypatch, c, cs, i, lane(i//5))
    record(c, i)
  c.LaC.pid.i = change
  c.camry_lane.finish(raw, 0., LIMITS, c.starpilot_path_recovery, c.LaC.pid, 0.)
  assert c.LaC.pid.i == expected


def marginal(frame, kind, side=1):
  m = lane(frame, width=3.5 if kind == 'confidence' else 3.73)
  if kind == 'confidence':
    m.laneLineProbs[side] = .76
    m.laneLineStds[side] = .26
  else:
    m.laneLineStds[side] = .22
  return m


@pytest.mark.parametrize('kind', ['confidence', 'precision'])
@pytest.mark.parametrize('side', [1, 2])
def test_dip_requires_recent_strict_evidence(monkeypatch, kind, side):
  c, cs = setup()
  width = 3.5 if kind == 'confidence' else 3.73
  ref = c.camry_lane
  for i in range(50):
    tick(monkeypatch, c, cs, i, marginal(i//5, kind, side))
    assert not ref.active
    record(c, i)
  for i in range(50, 100):
    tick(monkeypatch, c, cs, i, lane(i//5, width=width))
    record(c, i)
  assert ref.active and ref.runs == 1
  trusted = ref.trusted_at
  for i in range(100, 130):
    tick(monkeypatch, c, cs, i, marginal(i//5, kind, side))
    if i < 115:
      assert ref.active and ref.trusted_at == trusted
      assert c.starpilot_path_recovery.status['lane_reference_hysteresis'] == kind
    else:
      assert not ref.active
    record(c, i)
  assert ref.runs == 1 and ref.hysteresis_ticks == 15


def test_width_hysteresis_uses_current_two_line_fit(monkeypatch):
  c, cs = setup()
  ref = c.camry_lane
  for i in range(65):
    m = lane(i//5, width=3.5 if i < 50 else 3.63, offset=.20 if i < 50 else .23)
    tick(monkeypatch, c, cs, i, m)
    record(c, i)
  assert ref.active and ref.runs == 1 and ref.hysteresis == 'width'
  assert ref.offset == pytest.approx(.23)
  tick(monkeypatch, c, cs, 65, lane(13, width=3.71, offset=.23))
  assert not ref.active and ref.reason == 'width'


@pytest.mark.parametrize('case', ['floor', 'low', 'imprecise', 'both', 'gap', 'fault', 'driver', 'output', 'opening'])
def test_hysteresis_does_not_mask_loss(monkeypatch, case):
  c, cs = setup()
  if case == 'floor':
    c.lane_confidence_pct = 90
  for i in range(55):
    m = lane(i//5) if i < 50 else marginal(i//5, 'precision')
    tick(monkeypatch, c, cs, i, m)
    record(c, i)
  assert c.camry_lane.active and c.camry_lane.hysteresis == 'precision'
  m = marginal(11, 'precision')
  if case == 'floor': m.laneLineProbs[1] = .89
  if case == 'low': m.laneLineProbs[1] = .59
  if case == 'imprecise': m.laneLineStds[1] = .24
  if case == 'both': m.laneLineStds[2] = .21
  if case == 'gap': m.frameId += 1
  if case == 'fault': cs.steerFaultPermanent = True
  if case == 'driver': cs.steeringPressed = True
  if case == 'opening':
    right = m.laneLines[2]
    right.y = [y+.02*x for x, y in zip(right.x, right.y)]
  tick(monkeypatch, c, cs, 55, m, returned=1 if case == 'output' else 0)
  assert not c.camry_lane.active
  assert c.starpilot_path_recovery.status['lane_reference_hysteresis'] is None


@pytest.mark.parametrize('sign', [-1, 1])
def test_projected_error_tapers_extra_torque_through_center(monkeypatch, sign):
  c, cs = setup()
  r, ref = c.starpilot_path_recovery, c.camry_lane
  for i in range(51):
    tick(monkeypatch, c, cs, i, lane(i//5, offset=sign*.22))
    record(c, i)
  gains = []
  for error in (.25, .20, .15, .125, .10, .05, .01, 0.):
    ref.offset = sign*error
    ref.rate = ref.arc = 0.
    assert ref._goal(0.)*sign >= 0.
    gains.append(ref.recovery_gain)
    ref.finish(-sign*.4, 0., LIMITS, r, c.LaC.pid, 0.)
    assert r.status['centering_midpoint_check']['allowance_can'] == 100+round(250*ref.recovery_gain)
    ref.finish(sign*.4, 0., LIMITS, r, c.LaC.pid, 0.)
    assert r.status['centering_midpoint_check']['allowance_can'] == 100
  assert gains == sorted(gains, reverse=True)
  assert gains[:2] == [1., 1.] and gains[3] == pytest.approx(.5) and gains[-3:] == [0.]*3
  ref.offset, ref.rate = sign*.05, -sign*.30
  assert ref._goal(0.)*sign < 0. and ref.recovery_gain == 0.


@pytest.mark.parametrize('sign', [-1, 1])
def test_unresponsive_motor_still_permits_verified_toyota_steps(monkeypatch, sign):
  c, cs = setup()
  r, ref = c.starpilot_path_recovery, c.camry_lane
  requests = [0., 0.]
  for i in range(90):
    returned = round(requests[-2]*1500)
    tick(monkeypatch, c, cs, i, lane(i//5, offset=-sign*.25), returned=returned)
    raw = sign*.40 if 45 <= i < 75 else 0.
    req = ref.finish(raw, 0., LIMITS, r, c.LaC.pid, 0.)
    if i >= 45:
      expected = min(350, (i-44)*15) if i < 75 else max(0, 350-(i-74)*25)
      assert ref.active and round(req*1500) == sign*expected
    record(c, i, req)
    c.steer_limited = abs(req-returned/1500.) > .01
    requests.append(req)
  assert r.feedback.lane_checks > 20 and not r.feedback.lane_misses


@pytest.mark.parametrize('sign', [-1, 1])
def test_eps_change_does_not_pass_through_raw_request(monkeypatch, sign):
  c, cs = setup()
  r, ref = c.starpilot_path_recovery, c.camry_lane
  for i in range(50):
    tick(monkeypatch, c, cs, i, lane(i//5, offset=-sign*.24), returned=sign*350)
    record(c, i, sign*(365 if i == 49 else 350)/1500)
  tick(monkeypatch, c, cs, 50, lane(10, offset=-sign*.24), returned=sign*350)
  assert ref.active
  step = ref.finish(sign*.65, 0., LIMITS, r, c.LaC.pid, 0.)
  assert round(step*1500) == sign*350
  assert r.status['centering_midpoint_check']['achievable_pending_can'] == sign*350
  assert r.feedback.expected_step is None
  record(c, 50, step)
  tick(monkeypatch, c, cs, 51, lane(10, offset=-sign*.24), returned=sign*350)
  assert not ref.active


@pytest.mark.parametrize('speed', [16., 23.])
@pytest.mark.parametrize('side', ['left', 'right', 'both'])
def test_occupied_adjacent_lane_preserves_midpoint_and_torque(monkeypatch, speed, side):
  sequences = []
  for occupied in (False, True):
    c, cs = setup()
    cs.vEgo = speed
    r, ref = c.starpilot_path_recovery, c.camry_lane
    results = []
    requests = [0., 0.]
    for i in range(86):
      cs.leftBlindspot = occupied and side != 'right' and i < 65
      cs.rightBlindspot = occupied and side != 'left' and i >= 47
      m = lane(i//5, offset=.04, k=.00012, width=3.55, predicted=-.40)
      returned = round(requests[-2]*1500)
      value = tick(monkeypatch, c, cs, i, m, returned=returned)
      command = 0.
      if i >= 35:
        assert ref.active and ref.duration == i-34
        c.desired_curvature = value
        vm = NS(calc_curvature=lambda angle, v, roll: -(.00012 if i % 4 else .00016))
        raw, _, _ = c.LaC.update(True, cs, vm, NS(roll=0., angleOffsetDeg=0.), False, value, False, .42, None, m, None,
                                 fresh_inputs=True, centering=True, lane_reference=True, ordinary_lane=True)
        command = ref.finish(raw, 0., LIMITS, r, c.LaC.pid, 0.)
        results.append((value, ref.goal, raw, command))
        assert r.status['lane_reference_left_blindspot'] == cs.leftBlindspot
        assert r.status['lane_reference_right_blindspot'] == cs.rightBlindspot
      record(c, i, command)
      requests.append(command)
      c.steer_limited = abs(command-returned/1500.) > .01
    assert ref.runs == 1 and not r.feedback.lane_misses
    sequences.append(results)
  assert sequences[0] == sequences[1]


@pytest.mark.parametrize('case', ['signal', 'side', 'driver', 'gas', 'weak', 'stale', 'fault', 'lane_change'])
def test_occupied_side_does_not_override_other_exclusions(monkeypatch, case):
  c, cs = setup()
  cs.rightBlindspot = True
  for i in range(50):
    tick(monkeypatch, c, cs, i, lane(i//5))
    record(c, i)
  assert c.camry_lane.active
  m = lane(10)
  if case == 'signal': cs.rightBlinker = True
  if case == 'side': c.starpilot_path_recovery.wide.selected = 1
  if case == 'driver': cs.steeringPressed = True
  if case == 'gas': cs.gasPressed = True
  if case == 'weak': m.laneLineProbs[1] = .50
  if case == 'fault': cs.steerFaultTemporary = True
  if case == 'lane_change': m.meta.laneChangeState = 'laneChangeStarting'
  tick(monkeypatch, c, cs, 50, m, stale=case == 'stale')
  assert not c.camry_lane.active


@pytest.mark.parametrize('case', ['toward', 'away', 'wrong', 'stale', 'lost', 'expired'])
def test_handoff_requires_verified_step_toward_center(monkeypatch, case):
  c, cs = setup()
  r, ref = c.starpilot_path_recovery, c.camry_lane
  sign = 1 if case == 'away' else -1
  for i in range(50):
    tick(monkeypatch, c, cs, i, lane(i//5))
    record(c, i)
  assert ref.active
  # Reproduce a recently interrupted run with an exact return, a timed
  # pending request, and a software limit that has stayed set for 100 ms.
  ref.handoff_until = 10.49 if case == 'expired' else 10.7
  c.steer_limited = True
  r.feedback.lag_start = 10.30
  tick(monkeypatch, c, cs, 50, lane(10))
  assert not ref.active and ref.reason == 'sustained_limit'
  command = ref.finish(sign*.1, 0., LIMITS, r, c.LaC.pid, 0.)
  record(c, 50, command if case != 'wrong' else sign*.02)
  tick(monkeypatch, c, cs, 51, lane(10), stale=case=='stale')
  assert ref.active == (case in ('toward', 'lost'))
  if case == 'lost':
    record(c, 51, command)
    tick(monkeypatch, c, cs, 52, lane(10), returned=-14)
    assert not ref.active and ref.reason == 'lane_step_miss'


@pytest.mark.parametrize('sign', [-1, 1])
def test_crossing_limits_only_the_correction(sign):
  ref = CamryLaneReference()
  ref.arc = sign*.06
  ref.rate = sign*.15
  for offset, expected in ((0., .18), (.04, .18), (.085, .225), (.13, .27), (.24, .27)):
    ref.offset = sign*offset
    assert ref._goal(ref.arc) == pytest.approx(ref.arc + sign*expected)
  ref.offset = ref.rate = 0.
  assert ref._goal(ref.arc) == pytest.approx(ref.arc)
  # A small error still commands a correction in either direction.
  for offset in (.001, -.001):
    ref.offset = offset
    assert (ref._goal(ref.arc) - ref.arc)*offset > 0.


@pytest.mark.parametrize('sign', [-1, 1])
def test_bend_reentry_release_is_conditional(sign):
  ref = CamryLaneReference()
  ref.arc, ref.offset, ref.rate = sign*.77, sign*.23, sign*.20
  prior, wheel = sign*1.11, sign*1.05
  ref.goal = ref._goal(wheel)
  assert ref.goal == sign*.85
  assert ref._step(prior, wheel) == pytest.approx(sign*1.106)
  assert ref._step(sign*.851, wheel) == pytest.approx(sign*.85)
  assert ref._step(sign*.80, wheel) == pytest.approx(sign*.808)
  assert ref._step(-prior, wheel) == pytest.approx(sign*-1.102)
  for unsupported in (-wheel, sign*.84, 0.):
    assert ref._step(prior, unsupported) == pytest.approx(sign*1.102)
  for field, value in [('offset', sign*.09), ('rate', 0.), ('rate', -ref.rate),
                       ('arc', -ref.arc), ('goal', sign*.84), ('hysteresis', 'confidence')]:
    before = getattr(ref, field)
    setattr(ref, field, value)
    assert ref._step(prior, wheel) == pytest.approx(sign*1.102)
    setattr(ref, field, before)


@pytest.mark.parametrize('sign', [-1, 1])
def test_reacquire_bend_and_cancel_on_next_tick(monkeypatch, sign):
  c, cs = setup()
  cs.vEgo = 22.5
  v2 = cs.vEgo**2
  c.curvature = sign*1.05/v2
  c.desired_curvature = sign*1.11/v2
  for i in range(36):
    m = lane(i//5, sign*.23, sign*.20/cs.vEgo, sign*.77/v2, width=3.3)
    value = tick(monkeypatch, c, cs, i, m)
    record(c, i)
  assert c.camry_lane.active
  assert value*v2 == pytest.approx(sign*1.106)
  c.desired_curvature = value
  cs.steeringPressed = True
  tick(monkeypatch, c, cs, 36, m)
  assert not c.camry_lane.active and not c.camry_lane.frames


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('arc', [-.35, 0., .35])
def test_settled_midpoint_eases_the_correction_only(sign, arc):
  ref = CamryLaneReference()
  ref.arc = arc
  assert ref._goal(arc) == pytest.approx(arc)
  for cm, gain in [(1., .30), (2., .30), (3.75, .65), (5.5, 1.), (9., 1.)]:
    ref.offset = sign*cm/100.
    assert ref._goal(arc) == pytest.approx(arc + gain*ref.offset*.85/.44)
  # Recompute on each tick. There is no latched or stored correction.
  ref.offset = -.01*sign
  assert ref._goal(arc) == pytest.approx(arc + .30*ref.offset*.85/.44)


@pytest.mark.parametrize('sign', [-1, 1])
def test_settled_midpoint_restores_full_tracking_before_departure(sign):
  ref = CamryLaneReference()
  ref.arc = sign*.1
  for offset, rate in ((.018, .05), (.01, -.08), (0., .09), (.08, -.04)):
    ref.offset, ref.rate = sign*offset, sign*rate
    forward = ref.offset + .42*ref.rate
    expected = (ref.rate + forward*.85)/.44
    if abs(offset) <= .04:
      expected = max(-.18, min(.18, expected))
    assert ref._goal(ref.arc) == pytest.approx(ref.arc+expected)


@pytest.mark.parametrize('sign', [-1, 1])
def test_fast_crossing_keeps_correction_through_midpoint(sign):
  ref = CamryLaneReference()
  ref.arc = sign*.11
  for offset in (-.025, 0., .025):
    ref.offset = sign*offset
    for speed, correction in ((.15, .18), (.20, .225), (.25, .27), (.30, .27)):
      ref.rate = sign*speed
      assert ref._goal(ref.arc) == pytest.approx(ref.arc + sign*correction)
  ref.arc = sign*.77
  assert ref._goal(ref.arc) == pytest.approx(sign*.85)
  ref.rate = ref.offset = 0.
  assert ref._goal(ref.arc) == pytest.approx(ref.arc)


@pytest.mark.parametrize('sign', [-1, 1])
def test_approach_counts_wheel_slowing_in_position_projection(sign):
  ref = CamryLaneReference()
  ref.arc, ref.offset, ref.rate = sign*.10, sign*.06, -sign*.06
  # The wheel is already slowing the approach. Keep the observed rate
  # while the projection accounts for that change in position.
  projected = sign*(.06 - .42*.06 + .5*.15*.42**2)
  assert ref._goal(-sign*.05) == pytest.approx(ref.arc + (ref.rate+.85*projected)/.44)
  assert ref.projected == pytest.approx(projected)
  # Adverse wheel motion still enters both the rate and the projection.
  projected = sign*(.06 - .42*.06 - .5*.05*.42**2)
  assert ref._goal(sign*.15) == pytest.approx(ref.arc + (ref.rate-sign*.21*.05+.85*projected)/.44)


@pytest.mark.parametrize('sign', [-1, 1])
def test_fast_crossing_paces_only_supported_release(sign):
  ref = CamryLaneReference()
  ref.arc, ref.goal, ref.rate = sign*.11, sign*.38, sign*.30
  prior, wheel = sign*.56, sign*.48
  assert ref._step(prior, wheel) == pytest.approx(sign*.556)
  assert ref._step(sign*.382, wheel) == pytest.approx(ref.goal)
  assert ref._step(sign*.25, wheel) == pytest.approx(sign*.258)
  assert ref._step(-prior, wheel) == pytest.approx(-sign*.552)
  assert ref._step(prior, -wheel) == pytest.approx(sign*.552)
  assert ref._step(sign*.9, wheel) == pytest.approx(sign*.892)
  ref.rate = sign*.275
  assert ref._step(prior, wheel) == pytest.approx(sign*.554)
  for field, value in [('rate', sign*.25), ('rate', -ref.rate), ('arc', -ref.arc),
                       ('goal', -ref.goal), ('hysteresis', 'width')]:
    before = getattr(ref, field)
    setattr(ref, field, value)
    assert ref._step(prior, wheel) == pytest.approx(sign*.552)
    setattr(ref, field, before)


@pytest.mark.parametrize('sign', [-1, 1])
def test_crossing_taper_on_bend_in_direction_of_motion(sign):
  ref = CamryLaneReference()
  ref.rate = sign*.27
  for bend, correction in ((0., .27), (-.05, .225), (-.1, .18), (-.25, .18)):
    ref.arc = sign*bend
    assert ref._goal(ref.arc) == pytest.approx(ref.arc+sign*correction)


@pytest.mark.parametrize('sign', [-1, 1])
def test_established_heading_leads_a_crossing(sign):
  ref = CamryLaneReference()
  ref.offset = sign*.10
  heading, lateral = -sign*.12, -sign*.02
  ref.duration = 100
  assert ref._tracking_rate(heading, lateral) == pytest.approx(-sign*.08)
  ref.duration = 110
  assert ref._tracking_rate(heading, lateral) == pytest.approx(-sign*.096)
  ref.duration = 125
  assert ref._tracking_rate(heading, lateral) == pytest.approx(heading)
  # Preserve the original estimate for departure, slowing and disagreement.
  assert ref._tracking_rate(-heading, -lateral) == pytest.approx(sign*.08)
  assert ref._tracking_rate(lateral, heading) == pytest.approx(-sign*.06)
  assert ref._tracking_rate(-sign*.06, sign*.16) == pytest.approx(sign*.005)
  for ref.hysteresis in ('width', 'confidence', 'precision'):
    assert ref._tracking_rate(heading, lateral) == pytest.approx(-sign*.08)


@pytest.mark.parametrize('sign', [-1, 1])
def test_settled_rate_rejects_short_position_noise(sign):
  ref = CamryLaneReference()
  ref.offset = sign*.02
  for ref.duration, expected in [(150, .022), (175, .016), (200, .01)]:
    assert ref._tracking_rate(sign*.01, sign*.04) == pytest.approx(sign*expected)
  assert ref._tracking_rate(sign*.01, -sign*.04) == pytest.approx(sign*.01)
  # Restore the unfiltered departure estimate as the projected offset grows.
  assert ref._tracking_rate(sign*.11, sign*.16) == pytest.approx(sign*.13)
  ref.hysteresis = 'width'
  assert ref._tracking_rate(sign*.01, sign*.04) == pytest.approx(sign*.022)
  ref.hysteresis = None
  ref.duration = 0
  assert ref._tracking_rate(sign*.01, sign*.04) == pytest.approx(sign*.022)


@pytest.mark.parametrize('sign', [-1, 1])
def test_pace_small_settled_changes_only(sign):
  ref = CamryLaneReference()
  ref.goal = sign*.08
  for ref.duration, expected in [(200, .008), (225, .005), (250, .002)]:
    assert ref._step(0., 0.) == pytest.approx(sign*expected)
    assert ref._step(sign*.10, 0.) == pytest.approx(sign*(.10-expected))
    assert ref._step(sign*.079, 0.) == pytest.approx(ref.goal)
  for field, value in [('offset', sign*.08), ('rate', sign*.10), ('arc', sign*.20),
                       ('goal', sign*.18), ('hysteresis', 'confidence'), ('duration', 0)]:
    before = getattr(ref, field)
    setattr(ref, field, value)
    assert ref._step(0., 0.) == pytest.approx(sign*.008)
    setattr(ref, field, before)


@pytest.mark.parametrize('sign', [-1, 1])
def test_inside_bend_uses_current_heading_as_offset_grows(sign):
  ref = CamryLaneReference()
  ref.arc = -sign*.2
  ref.offset = sign*.10
  heading, lateral = sign*.02, sign*.12
  for ref.duration, expected in [(100, .06), (110, .044), (125, .02)]:
    assert ref._tracking_rate(heading, lateral) == pytest.approx(sign*expected)
  # A turn in the heading can precede the change in measured displacement.
  assert ref._tracking_rate(-heading, lateral) == pytest.approx(-heading)
  for ref.offset, expected in [(sign*.075, .04), (sign*.05, .06), (-sign*.10, .06)]:
    assert ref._tracking_rate(heading, lateral) == pytest.approx(sign*expected)
  ref.offset = sign*.10
  ref.arc = 0.
  assert ref._tracking_rate(heading, lateral) == pytest.approx(sign*.06)
  ref.arc = -sign*.2
  for ref.hysteresis in ('width', 'confidence', 'precision'):
    assert ref._tracking_rate(heading, lateral) == pytest.approx(sign*.06)


@pytest.mark.parametrize('sign', [-1, 1])
def test_inside_bend_anticipates_departure_only_on_established_lines(sign):
  ref = CamryLaneReference()
  ref.offset = sign*.04
  ref.rate = sign*.12
  ref.arc = -sign*.2
  for ref.duration, expected in [(100, .18), (110, .21168), (125, .27)]:
    assert ref._goal(ref.arc) == pytest.approx(ref.arc+sign*expected)
  for ref.hysteresis in ('width', 'confidence', 'precision'):
    assert ref._goal(ref.arc) == pytest.approx(ref.arc+sign*.18)
  ref.hysteresis = None
  for ref.arc in (0., sign*.2):
    assert ref._goal(ref.arc) == pytest.approx(ref.arc+sign*.18)
  ref.arc = -sign*.2
  ref.offset = -sign*.10
  ref.rate = sign*.18
  # Still short of the midpoint at the steering delay.
  assert ref._goal(ref.arc) == pytest.approx(ref.arc+sign*(.18+.09*20/27))
  ref.offset = sign*.04
  ref.rate = -sign*.12
  assert ref._goal(ref.arc) == pytest.approx(ref.arc-sign*.18)


def bend_tick(monkeypatch, c, cs, i, sign, *, pending=150, returned=150, stale=False, **kwargs):
  c.desired_curvature = sign*.126/cs.vEgo**2
  c.curvature = sign*.14/cs.vEgo**2
  m = lane(i//5, offset=sign*.27, k=sign*.05/cs.vEgo**2, width=3.4, **kwargs)
  result = tick(monkeypatch, c, cs, i, m, returned=sign*returned, stale=stale)
  record(c, i, sign*pending/1500)
  return result


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('predicted', [-.3, 0., .3])
def test_shallow_bend_entry_preserves_arc_and_step(monkeypatch, sign, predicted):
  c, cs = setup()
  ref = c.camry_lane
  for i in range(35):
    bend_tick(monkeypatch, c, cs, i, sign, predicted=predicted)
    assert ref.entry_ticks == 0
  result = bend_tick(monkeypatch, c, cs, 35, sign, predicted=predicted)
  assert ref.duration == ref.entry_runs == ref.entry_ticks == 1
  assert ref.entry_weight == pytest.approx(sign)
  assert ref.goal*sign == pytest.approx(.05+.30*.27, abs=.002)
  assert ref.arc*sign <= ref.goal*sign < ref.last_entry['original_mps2']*sign
  assert abs(result*cs.vEgo**2*sign-.126) <= .008001
  status = c.starpilot_path_recovery.status
  assert status['lane_reference_last_entry']['ticks'] == 1
  assert status['lane_reference_entry_reduction_mps2']*sign > .15
  assert status['centering_midpoint_check']['aim_mps2'] == ref.goal


@pytest.mark.parametrize('reason', ['press','fault','stale','signal','side','brake','gas','mismatch'])
def test_bend_entry_drops_on_exclusion(monkeypatch, reason):
  c, cs = setup()
  for i in range(40):
    bend_tick(monkeypatch, c, cs, i, 1.)
  assert c.camry_lane.entry_ticks == 5
  if reason == 'press': cs.steeringPressed = True
  if reason == 'fault': cs.steerFaultTemporary = True
  if reason == 'signal': cs.rightBlinker = True
  if reason == 'brake': cs.brakePressed = True
  if reason == 'gas': cs.gasPressed = True
  if reason == 'side': c.starpilot_path_recovery.wide.selected = 1
  bend_tick(monkeypatch, c, cs, 40, 1., stale=reason == 'stale', returned=149 if reason == 'mismatch' else 150)
  assert not c.camry_lane.active and not c.camry_lane.entry_weight
  assert c.camry_lane.entry_ticks == 5
  assert c.starpilot_path_recovery.status['lane_reference_entry_reduction_mps2'] == 0.


@pytest.mark.parametrize('sign', [-1., 1.])
def test_bend_entry_fades_once_and_preserves_countersteer(monkeypatch, sign):
  c, cs = setup()
  ref = c.camry_lane
  for i in range(35):
    bend_tick(monkeypatch, c, cs, i, sign)
  effects = []
  for i in range(35, 133):
    bend_tick(monkeypatch, c, cs, i, sign)
    effects.append(sign*c.starpilot_path_recovery.status['lane_reference_entry_reduction_mps2'])
  assert effects[55] > effects[70] > effects[84] > 0.
  assert not any(effects[85:]) and ref.entry_ticks == 85 and ref.entry_runs == 1
  ref.duration, ref.entry_weight = 40, sign
  ref.goal = ref.arc - sign*.15
  assert ref._entry_reduction(sign*.1, sign*.14, None) == 0.
  ref.hysteresis = 'confidence'
  ref.goal = ref.arc + sign*.27
  assert ref._entry_reduction(sign*.1, sign*.14, None) == 0. and not ref.entry_weight
  ref.hysteresis = None
  assert ref._entry_reduction(sign*.1, sign*.14, None) == 0.


@pytest.mark.parametrize('pending, returned', [(0,150), (-1,150), (150,0), (150,-1)])
def test_bend_entry_checks_pending_and_prior_effort_independently(monkeypatch, pending, returned):
  c, cs = setup()
  for i in range(36):
    bend_tick(monkeypatch, c, cs, i, 1., pending=pending if i == 34 else returned, returned=returned)
  assert c.camry_lane.active and not c.camry_lane.entry_ticks
  assert not c.camry_lane.entry_weight
