from types import SimpleNamespace as State

import pytest

from cereal import car

from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import FrogPilotCamryTorque


def controller():
  tune = State(kp=1., ki=.1, latAccelFactor=2.37, latAccelOffset=0., friction=.13, steeringAngleDeadzoneDeg=0.)
  cp = State(steerLimitTimer=.4, steerActuatorDelay=.12, lateralTuning=State(torque=tune))
  return FrogPilotCamryTorque(cp, None)


@pytest.mark.parametrize("speed", [1., 12., 34.])
def test_frogpilot_feedback_and_camry_direction(speed):
  ctrl = controller()
  state = State(vEgo=speed, steeringAngleDeg=0., steeringPressed=False, steeringTorque=0.)
  vm = State(calc_curvature=lambda angle, speed, roll: 0.)
  params = State(angleOffsetDeg=0., roll=0.)
  command = lambda curvature: ctrl.update(True, state, vm, params, False, curvature, False, .22, None, None, None)
  steer, _, log = command(.0001)
  assert log.active and log.p > 0 and -1 <= steer < 0
  state.steeringPressed, state.steeringTorque = True, 20.
  assert command(.0001)[0] == 0.
  state.steeringPressed = False
  assert command(.0001)[0] == 0.
  for _ in range(24):
    steer, _, _ = command(.0001)
  assert steer < 0.


def test_friction_is_in_lateral_acceleration_units_and_bad_tune_is_ignored():
  ctrl = controller()
  ctrl.update_live_torque_params(2.5, .02, .1)
  assert ctrl.pid.pos_limit == 2.5 and ctrl.pid.neg_limit == -2.5
  ctrl.update_live_torque_params(float("nan"), 0., .2)
  assert ctrl.pid.pos_limit == 2.5 and ctrl.torque_params.friction == .1


@pytest.mark.parametrize("curvature", [-.001, 0., .001])
def test_active_camry_command_serializes(curvature):
  ctrl = controller()
  state = State(vEgo=12., steeringAngleDeg=0., steeringPressed=False, steeringTorque=0.)
  vm = State(calc_curvature=lambda angle, speed, roll: 0.)
  params = State(angleOffsetDeg=0., roll=0.)
  command = car.CarControl.new_message()
  command.actuators.steer, command.actuators.steeringAngleDeg, _ = ctrl.update(
    True, state, vm, params, False, curvature, False, .22, None, None, None)
  with car.CarControl.from_bytes(command.to_bytes()) as decoded:
    assert decoded.actuators.steer == pytest.approx(command.actuators.steer)


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('residual', [0., 44., 78.])
def test_opposing_return_keeps_hold_and_limits_first_request(side, residual):
  ctrl = controller()
  cs = State(vEgo=31., steeringPressed=True, steeringTorque=side*150.)
  command = lambda v: ctrl.yield_to_driver(v*side, True, cs, .25)*side
  assert command(-.35) == 0.
  cs.steeringPressed, cs.steeringTorque = False, residual*side
  assert [command(-.35) for _ in range(25)] == [0.]*25
  assert [command(-.35) for _ in range(10)] == pytest.approx([-.01*i for i in range(1, 11)])
  assert command(-.04) == pytest.approx(-.04)
  assert ctrl.return_limit is None


@pytest.mark.parametrize('action', ['inactive', 'agree', 'pressed', 'slow', 'zero'])
def test_return_cannot_retain_or_add_torque(action):
  ctrl = controller()
  cs = State(vEgo=31., steeringPressed=True, steeringTorque=150.)
  assert ctrl.yield_to_driver(-.5, True, cs, .01) == 0.
  cs.steeringPressed = False
  assert ctrl.yield_to_driver(-.5, True, cs, .01) == 0.
  assert ctrl.yield_to_driver(-.5, True, cs, .01) == -.01
  cs.steeringPressed = action == 'pressed'
  cs.vEgo = 4. if action == 'slow' else 31.
  wanted = {'agree': .2, 'zero': 0.}.get(action, -.5)
  result = ctrl.yield_to_driver(wanted, action != 'inactive', cs, .01)
  assert result == (0. if action in ('inactive', 'pressed') else wanted)
  assert ctrl.return_limit is None
