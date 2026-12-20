"""Controller state while yielding the wheel and aligned steering evidence."""
from types import SimpleNamespace as State
import json

import pytest

from cereal import messaging
from openpilot.selfdrive.frogpilot.diagnostics import torque_evidence
from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller


def command(ctrl, cs, accel, delay=.42):
  vm = State(calc_curvature=lambda *args: 0.)
  params = State(angleOffsetDeg=0., roll=0.)
  return ctrl.update(True, cs, vm, params, False, accel/cs.vEgo**2, False, delay, None, None, None)


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('speed', [5., 8., 15., 30.])
@pytest.mark.parametrize('frames', [1, 42, 100])
def test_no_integral_from_driver_hold(side, speed, frames):
  ctrl = controller()
  cs = State(vEgo=speed, steeringAngleDeg=0., steeringPressed=True, steeringTorque=150.*side)
  # Aligned steering can pass through the hold. The held effort must
  # disappear on a zero demand without leaving a stored turn request.
  for tick in range(frames + 1):
    cs.steeringPressed = tick == 0
    steer, _, state = command(ctrl, cs, -.05*side, delay=frames*.01)
    assert steer * side > 0. and state.active
    assert ctrl.driver_hold_frames == frames-tick
    assert state.i == ctrl.pid.i == 0.
  assert command(ctrl, cs, 0.)[0] == pytest.approx(0., abs=1e-12)
  assert command(ctrl, cs, .05*side)[2].i * side > 0.


@pytest.mark.parametrize('side', [-1., 1.])
def test_driver_hold_stops_windup_without_discarding_an_aligned_integral(side):
  ctrl = controller()
  cs = State(vEgo=6., steeringAngleDeg=0., steeringPressed=False, steeringTorque=150.*side)
  for _ in range(20):
    command(ctrl, cs, -.05*side)
  stored = ctrl.pid.i
  assert stored * side < 0.
  cs.steeringPressed = True
  command(ctrl, cs, -.05*side)
  cs.steeringPressed = False
  for _ in range(21):
    assert command(ctrl, cs, -.05*side)[0] * side > 0.
    assert ctrl.pid.i == stored
  # Opposing torque still yields immediately. The final tick is held
  # and return after it still uses the existing 15-unit rise.
  for _ in range(21):
    assert command(ctrl, cs, .05*side)[0] == 0.
    assert ctrl.pid.i == 0.
  assert ctrl.return_limit == 0.
  assert command(ctrl, cs, .05*side)[0] == pytest.approx(-.01*side)
  assert ctrl.pid.i == 0.


@pytest.mark.parametrize('side', [-1., 1.])
def test_repeated_press_changes_direction_and_restarts_hold(side):
  ctrl = controller()
  cs = State(vEgo=10., steeringAngleDeg=0., steeringPressed=True, steeringTorque=150.*side)
  assert command(ctrl, cs, .05*side)[0] == 0.
  cs.steeringPressed = False
  for _ in range(20):
    command(ctrl, cs, -.05*side)
  cs.steeringTorque = -150.*side
  cs.steeringPressed = True
  assert command(ctrl, cs, -.05*side)[0] == 0.
  assert ctrl.driver_hold_frames == 42 and ctrl.pid.i == 0.
  cs.steeringPressed = False
  for _ in range(42):
    assert command(ctrl, cs, .05*side)[0]*side < 0.
    assert ctrl.pid.i == 0.
  assert ctrl.return_limit is None and ctrl.driver_hold_frames == 0


class Snapshot(dict):
  def __init__(self):
    super().__init__({k: getattr(messaging.new_message(k), k) for k in ('controlsState', 'carOutput')})
    self.valid = dict.fromkeys(self, True)
    self.alive = dict.fromkeys(self, True)
    self.logMonoTime = dict(controlsState=9_997_000_000, carOutput=9_990_000_000)
    self['controlsState'].lateralPlanMonoTime = 9_957_000_000
    pid = self['controlsState'].lateralControlState.init('torqueState')
    pid.active = True
    pid.p, pid.i, pid.d, pid.f, pid.output = .08, -.11, 0., .24, -.12
    pid.desiredLateralAccel, pid.actualLateralAccel = .03, -.05
    out = self['carOutput'].actuatorsOutput
    out.toadPilotHighTorqueTargetCan = -315
    out.steerOutputCan = -314
    out.toadPilotSteerRequest = True


def test_torque_terms_and_asynchronous_motor_return():
  sm = Snapshot()
  expected = dict(controls_ns=9_997_000_000, model_ns=9_957_000_000, saturated=False,
                  p=.08, i=-.11, d=0., f=.24, output=-.12, desired_mps2=.03, wheel_mps2=-.05,
                  output_ns=9_990_000_000, target_can=-315., returned_can=-314., steer_request=True)
  assert json.loads(json.dumps(torque_evidence(sm, 10.), allow_nan=False)) == expected
  sm['carOutput'].actuatorsOutput.toadPilotSteerRequest = False
  assert torque_evidence(sm, 10.)['steer_request'] is False


@pytest.mark.parametrize('service', ['controlsState', 'carOutput'])
@pytest.mark.parametrize('problem', ['missing', 'stale', 'future', 'dead', 'invalid', 'nan'])
def test_invalid_torque_evidence(service, problem):
  sm = Snapshot()
  if problem == 'missing':
    del sm.logMonoTime[service]
  elif problem == 'stale':
    sm.logMonoTime[service] = 9_969_999_999
  elif problem == 'future':
    sm.logMonoTime[service] = 10_000_000_001
  elif problem == 'dead':
    sm.alive[service] = False
  elif problem == 'invalid':
    sm.valid[service] = False
  elif service == 'carOutput':
    sm[service].actuatorsOutput.steerOutputCan = float('nan')
  else:
    sm[service].lateralControlState.torqueState.f = float('nan')
  row = torque_evidence(sm, 10.)
  if service == 'controlsState':
    assert row is None
  else:
    assert row['i'] == -.11 and 'output_ns' not in row and 'target_can' not in row and 'returned_can' not in row


def test_inactive_and_non_torque_log():
  sm = Snapshot()
  state = sm['controlsState'].lateralControlState
  state.torqueState.active = False
  assert torque_evidence(sm, 10.) is None
  state.init('pidState')
  assert torque_evidence(sm, 10.) is None


@pytest.mark.parametrize('active,valid', [(True, True), (False, True), (True, False)])
def test_drive_recording_captures_only_valid_active_requests(active, valid):
  from openpilot.selfdrive.frogpilot.diagnostics import driving_sample

  sm = Snapshot()
  for name in ('carState', 'carControl', 'modelV2', 'longitudinalPlan', 'frogpilotPlan', 'frogpilotCarState', 'radarState'):
    sm[name] = getattr(messaging.new_message(name), name)
    sm.valid[name] = sm.alive[name] = True
  sm['carState'].canValid = valid
  sm['carControl'].latActive = active
  sample = driving_sample(sm, 10.)
  assert sample['torque'] == (torque_evidence(sm, 10.) if active and valid else None)
