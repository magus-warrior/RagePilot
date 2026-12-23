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
  c.camry_lane = CamryLaneReference()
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
                                  'side', 'blind', 'disabled', 'weak', 'jump', 'bad_can', 'edge', 'width', 'repeated',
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
  if case == 'blind': cs.rightBlindspot = True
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
