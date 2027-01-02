"""A brief motor torque drop lowers the returned command. It is verified feedback, not a lost return."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.car import apply_meas_steer_torque_limits as limit
from openpilot.selfdrive.frogpilot.tests.test_camry_lane_reference import LIMITS, lane, record, setup, tick
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import camry_packet


def drive(monkeypatch, sign, motor, *, ticks=130, raw=.42, tamper=None, before=None):
  """Hold a 630-unit request. card limits each packet with the prior tick's motor torque."""
  c, cs = setup()
  c.camry_torque_limits = LIMITS
  r, requests, sent, eps, rows = c.starpilot_path_recovery, [0., 0.], 0, 0., []
  for i in range(ticks):
    target = round(requests[-2]*1500)
    sent = limit(target, sent, eps, LIMITS)
    eps = float(motor(i, sent*sign)*sign)
    cs.steeringTorqueEps = eps
    packet = camry_packet(sent)
    packet.toadPilotHighTorqueTargetCan = target
    if tamper:
      tamper(i, packet, sign)
    if before:
      before(i, c, cs)
    with monkeypatch.context() as m:
      # tick() builds a packet from one value. Supply the limited packet.
      m.setattr('openpilot.selfdrive.frogpilot.tests.test_camry_lane_reference.camry_packet', lambda _: packet)
      tick(monkeypatch, c, cs, i, lane(i//5, offset=-sign*.25), returned=sent)
    req = c.camry_lane.finish(sign*raw if i >= 45 else 0., eps, LIMITS, r, c.LaC.pid, 0.)
    record(c, i, req)
    c.steer_limited = abs(req-packet.steer) > .01
    requests.append(req)
    rows.append(NS(i=i, target=target*sign, sent=sent*sign, request=round(req*1500)*sign,
                   active=c.camry_lane.active, blocked=r.feedback.blocked_by, reason=c.camry_lane.reason))
  return rows, r


def dropped(start, length, value=0.):
  return lambda i, sent: value if start <= i < start+length else float(sent)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('length', [1, 2, 3, 4])
@pytest.mark.parametrize('value', [0., -400., 60.])
def test_motor_drop_keeps_tracking_and_recovers(monkeypatch, sign, length, value):
  rows, _ = drive(monkeypatch, sign, dropped(100, length, value))
  assert any(x.target != x.sent for x in rows[100:106]), 'the motor limit must bind'
  assert all(x.active for x in rows[45:]), [(x.i, x.reason) for x in rows[45:] if not x.active]
  low = min(x.sent for x in rows[100:112])
  assert low >= rows[100].sent-25*length-25
  # Back at the full request at Toyota's normal rise of 15 per tick.
  assert rows[100+length+2+(630-low)//15+2].sent == rows[99].sent


@pytest.mark.parametrize('sign', [-1, 1])
def test_drop_does_not_lower_the_following_request_twice(monkeypatch, sign):
  rows, _ = drive(monkeypatch, sign, dropped(100, 2))
  for x in rows[100:110]:
    assert x.request >= x.sent-25


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('case', ['one_unit_low', 'one_unit_high', 'wrong_target', 'motor_missing', 'no_motor_cause'])
def test_unexplained_return_still_ends_tracking(monkeypatch, sign, case):
  def tamper(i, packet, s):
    if i == 101 and case in ('one_unit_low', 'one_unit_high', 'no_motor_cause'):
      change = {'one_unit_low': -1, 'one_unit_high': 1, 'no_motor_cause': -25}[case]*s
      packet.steerOutputCan += change
      packet.steer = packet.steerOutputCan/1500.
    if i == 101 and case == 'wrong_target':
      packet.toadPilotHighTorqueTargetCan += 2*s

  def before(i, c, cs):
    if case == 'motor_missing' and i == 100:
      cs.steeringTorqueEps = float('nan')
  motor = dropped(200, 1) if case == 'no_motor_cause' else dropped(100, 2)
  rows, _ = drive(monkeypatch, sign, motor, ticks=104, tamper=tamper, before=before)
  # A missing motor reading already ends tracking on the tick it is missing.
  assert rows[99].active and rows[100].active == (case != 'motor_missing') and not rows[101].active


@pytest.mark.parametrize('sign', [-1, 1])
def test_unresponsive_motor_stays_inside_toyota_envelope(monkeypatch, sign):
  rows, _ = drive(monkeypatch, sign, lambda i, sent: 0., ticks=200)
  assert max(x.sent for x in rows) == 350
  assert max(x.request for x in rows) <= 365


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('case', ['fault', 'driver', 'blinker', 'brake'])
def test_vetoes_end_tracking_during_a_drop(monkeypatch, sign, case):
  def before(i, c, cs):
    if i >= 101:
      setattr(cs, dict(fault='steerFaultTemporary', driver='steeringPressed', blinker='leftBlinker', brake='brakePressed')[case], True)
  rows, _ = drive(monkeypatch, sign, dropped(100, 3), ticks=103, before=before)
  assert rows[100].active and not rows[101].active


def test_drive_log_keeps_motor_torque():
  import inspect
  from openpilot.selfdrive.frogpilot import diagnostics
  assert 'motor_torque=' in inspect.getsource(diagnostics)
