from types import SimpleNamespace as State

import pytest

from cereal import car

from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import CurveExit, FrogPilotCamryTorque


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


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('event', ['rebound', 'no_reversal', 'tighter', 'other_turn', 'under', 'countersteer', 'inactive',
                                   'stale', 'straight', 'invalid', 'constant'])
def test_curve_exit_only_damps_a_rebound_while_over_target(side, event):
  damp = CurveExit()

  def step(steer, target, actual=2., eligible=True):
    return side * damp.update(steer * side, target * side / 100., actual * side, 10., eligible)

  base = .4 if event == 'straight' else 1.6
  for frame in range(20):
    target = base - (.01 * frame if event != 'constant' else 0.)
    request = .1 if frame >= 16 and event != 'no_reversal' else -.2
    assert step(request, target) == request
  if event == 'stale':
    for frame in range(41):
      assert step(0., 1.41 - .01 * frame) == 0.
    target = 1.
  target = {'tighter': 1.44, 'other_turn': -1.4}.get(event, target)
  actual = {'under': 1.2, 'invalid': float('nan')}.get(event, 2.)
  steer = .15 if event == 'countersteer' else -.3
  out = step(steer, target, actual, event != 'inactive')
  if event == 'rebound':
    assert -.15 < out < 0.
    assert step(0., 1.38) == 0.
    assert step(.2, 1.37) == .2
    assert step(-.5, 1.42) == -.5
  else:
    assert out == steer


@pytest.mark.parametrize('override', ['none', 'brake', 'fault', 'signal', 'driver', 'lane_change', 'can', 'limited', 'inactive', 'speed'])
def test_curve_exit_in_active_torque_control(override):
  ctrl = controller()
  cs = State(vEgo=10., steeringAngleDeg=-20., steeringPressed=False, steeringTorque=0., canValid=True,
             leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=True, steerFaultTemporary=False, steerFaultPermanent=False)
  model = State(meta=State(laneChangeState='off'))
  params = State(angleOffsetDeg=0., roll=0.)
  vm = State(calc_curvature=lambda angle, speed, roll: -actual / speed**2 if angle else 0.)
  actual = 2.3
  for frame in range(20):
    _, _, log = ctrl.update(True, cs, vm, params, True, (1.6 - .02*frame)/100., False, .42, None, model, None)
  assert log.output > 0.
  cs.brakePressed = override == 'brake'
  cs.steerFaultTemporary = override == 'fault'
  cs.leftBlinker = override == 'signal'
  cs.steeringPressed, cs.steeringTorque = override == 'driver', -160.
  cs.canValid = override != 'can'
  model.meta.laneChangeState = 'laneChangeStarting' if override == 'lane_change' else 'off'
  if override == 'speed':
    cs.vEgo = 19.
  actual = 1.34
  steer, _, log = ctrl.update(override != 'inactive', cs, vm, params, True, 1.2/cs.vEgo**2, override == 'limited', .42, None, model, None)
  assert log.output == pytest.approx(steer)
  raw = -ctrl.pid.control / ctrl.torque_params.latAccelFactor
  if override == 'none':
    assert raw < steer < 0.
  elif override == 'inactive':
    assert steer == 0.
  else:
    assert steer == pytest.approx(raw)


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('case', ['straight', 'slow', 'weak', 'blind', 'gas', 'brake', 'signal', 'turn', 'lane_change',
                                  'driver', 'limited', 'steering_rate', 'curve', 'invalid', 'step', 'fault'])
def test_camry_city_centering_filters_small_errors_only_on_clear_straights(side, case):
  ctrl = controller()
  cs = State(vEgo=10., steeringAngleDeg=side*2., steeringPressed=False, steeringTorque=0., canValid=True, steeringRateDeg=0.,
             leftBlinker=False, rightBlinker=False, brakePressed=False, gasPressed=False, steerFaultTemporary=False, steerFaultPermanent=False)
  model = State(meta=State(laneChangeState='off', turnDirection='none'), laneLineProbs=[0., .95, .95, 0.])
  params = State(angleOffsetDeg=0., roll=0.)
  vm = State(calc_curvature=lambda angle, speed, roll: -side*(target-error)/speed**2 if angle else 0.)
  target, error = .03, .005

  def step(limited=False):
    return ctrl.update(True, cs, vm, params, True, side*target/cs.vEgo**2, limited, .42, None, model, None)[2]

  for _ in range(5):
    step()
  assert len(ctrl.error_filter.errors) == 3
  error = .015
  if case == 'slow':
    cs.vEgo = 7.9
  elif case == 'weak':
    model.laneLineProbs[1] = .84
  elif case == 'blind':
    cs.rightBlindspot = True
  elif case == 'gas':
    cs.gasPressed = True
  elif case == 'brake':
    cs.brakePressed = True
  elif case == 'signal':
    cs.leftBlinker = True
  elif case == 'turn':
    model.meta.turnDirection = 'turnRight'
  elif case == 'lane_change':
    model.meta.laneChangeState = 'preLaneChange'
  elif case == 'driver':
    cs.steeringPressed = True
  elif case == 'steering_rate':
    cs.steeringRateDeg = 8.
  elif case == 'curve':
    target = .26
  elif case == 'invalid':
    cs.canValid = False
  elif case == 'step':
    error = .07
  elif case == 'fault':
    cs.steerFaultTemporary = True
  log = step(case == 'limited')
  if case == 'straight':
    assert log.error*side == pytest.approx((.025/3)*(1. + 1.3**2))
    error = -.002
    assert step().error*side <= 0.
  else:
    assert len(ctrl.error_filter.errors) == (1 if case == 'step' else 0)


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('explicit', [False, True])
def test_camry_reactivation_clears_steering_history_and_preserves_live_tune(side, explicit):
  ctrl = controller()
  ctrl.update_live_torque_params(2.5, 0., .1)
  cs = State(vEgo=16., steeringAngleDeg=0., steeringPressed=False, steeringTorque=0.)
  vm = State(calc_curvature=lambda *args: 0.)
  params = State(angleOffsetDeg=0., roll=0.)

  def command(active, accel):
    return ctrl.update(active, cs, vm, params, False, accel/cs.vEgo**2, False, .42, None, None, None)

  for _ in range(100):
    command(True, .10*side)
  assert side*ctrl.pid.i > .01 and any(ctrl.requested_lateral_accel_buffer)
  if explicit:
    ctrl.reset()
  else:
    steer, _, state = command(False, .1*side)
    assert steer == 0. and not state.active
  assert ctrl.pid.i == 0. and ctrl.previous_measurement is None
  assert not any(ctrl.requested_lateral_accel_buffer) and ctrl.driver_hold_frames == 0
  assert ctrl.pid.pos_limit == 2.5 and ctrl.torque_params.friction == .1
  for _ in range(10):
    ctrl.reset()
    assert command(False, 0.)[0] == 0.
  assert command(True, 0.)[0] == pytest.approx(0., abs=1e-12)
  assert ctrl.measurement_rate_filter.x == 0.


@pytest.mark.parametrize("side", [-1., 1.])
def test_model_rise_smoothing_bounds_and_release(side):
  ctrl = controller()
  smooth = ctrl.rebound.smooth_city_rise

  def step(value, eligible=True):
    return side * smooth(side * value, eligible)

  for _ in range(5):
    assert step(.1) == pytest.approx(.1)
  assert step(.15) == pytest.approx(.13)
  assert step(.14) == .14
  assert step(0.) == 0.
  assert step(.1) == .1
  assert step(.12) == pytest.approx(.11)
  assert step(-.12) == -.12
  assert step(-.2) == -.2
  assert step(-.21, False) == -.21
  assert step(.1) == .1
  assert [step(.12) for _ in range(5)][-1] == pytest.approx(.12)
  assert step(.5) == .5
  assert not ctrl.rebound.city_demands


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['weak_left', 'weak_right', 'neither', 'both', 'driver', 'inactive', 'brake', 'signal', 'gas',
                                  'blind', 'shift', 'lane_change', 'turn', 'trim', 'limited', 'invalid', 'stale', 'fault', 'rate',
                                  'highway', 'crawl', 'nan', 'centering', 'standstill'])
def test_model_only_rise_conditions_and_handover(side, case):
  ctrl = controller()
  cs = State(vEgo=15., gearShifter='drive', standstill=False, steeringAngleDeg=0., steeringRateDeg=0., steeringPressed=False,
             steeringTorque=side*140., canValid=True, leftBlindspot=False, rightBlindspot=False, leftBlinker=False,
             rightBlinker=False, brakePressed=False, gasPressed=False, steerFaultTemporary=False, steerFaultPermanent=False)
  vm = State(calc_curvature=lambda *args: 0.)
  params = State(angleOffsetDeg=0., roll=0.)
  model = State(action=State(desiredCurvature=0.), laneLineProbs=[0., .3, .96], meta=State(turnDirection='none', laneChangeState='off'))

  def step(accel, event=None):
    model.action.desiredCurvature = side * accel / cs.vEgo**2
    target = model.action.desiredCurvature + (.00001 if event == 'trim' else 0.)
    return ctrl.update(event != 'inactive', cs, vm, params, False, target, event == 'limited', .35, None, model, None,
                       centering=event == 'centering', fresh_inputs=event != 'stale')[0]

  for _ in range(5):
    step(.03)
  assert len(ctrl.rebound.city_demands) == 5
  if case == 'weak_right': model.laneLineProbs = [0., .96, .3]
  if case == 'neither': model.laneLineProbs[2] = .4
  if case == 'both': model.laneLineProbs[1] = .95
  if case == 'nan': model.laneLineProbs[2] = float("nan")
  if case == 'driver': cs.steeringPressed = True
  if case == 'brake': cs.brakePressed = True
  if case == 'gas': cs.gasPressed = True
  if case == 'blind': cs.leftBlindspot = True
  if case == 'signal': cs.rightBlinker = True
  if case == 'shift': cs.gearShifter = 'reverse'
  if case == 'lane_change': model.meta.laneChangeState = 'preLaneChange'
  if case == 'turn': model.meta.turnDirection = 'turnLeft'
  if case == 'invalid': cs.canValid = False
  if case == 'fault': cs.steerFaultTemporary = True
  if case == 'rate': cs.steeringRateDeg = 7.
  if case == 'highway': cs.vEgo = 22.
  if case == 'crawl': cs.vEgo = 7.99
  if case == 'standstill': cs.standstill = True
  actual = step(.04, case)
  if case in ('weak_left', 'weak_right'):
    assert 0. < abs(actual) < abs(ctrl.rebound.city_demands[-1])
  else:
    assert not ctrl.rebound.city_demands
  if case in ('driver', 'inactive'):
    assert actual == 0.
