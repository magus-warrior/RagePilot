"""Camry torque feedback during steady centering, ramp-up and release."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.car import apply_meas_steer_torque_limits
from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.frogpilot.tests.test_camry_lane_reference import LIMITS
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import camry_packet
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import setup_mode


def command(monkeypatch, sign, case, *, limited=True, fresh=True, exact=True):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  ctrl, lane = c.LaC, c.camry_lane
  f = ctrl.recovery.feedback
  cs.vEgo = 20.
  now = 10.029
  # A positive lateral acceleration requests negative Toyota torque.
  f.check(camry_packet(-sign*320), 10.005, 10.009, True, False)
  f.record(10., -sign*335/1500., True)
  f.record(10.01, -sign*350/1500., True)
  f.check(camry_packet(-sign*335), 10.015, 10.019, True, False)
  pending = 385 if case == 'pending' else 362
  f.record(10.02, -sign*pending/1500., True)
  packet = camry_packet(-sign*350)
  if not exact:
    packet.toadPilotHighTorqueTargetCan = -sign*351
  if case == 'missing_request':
    packet.toadPilotSteerRequest = False
  if case == 'high':
    packet = camry_packet(-sign*1200)
  f.check(packet, 10.025 if fresh else 9.98, now, True, limited)
  cs.steeringTorqueEps = sign*200 if case == 'motor' else -sign*350
  if case == 'motor':
    assert f.previous_exact and not f.blocked_by
    assert apply_meas_steer_torque_limits(-sign*pending, f.returned_can, cs.steeringTorqueEps, LIMITS) == -sign*350
  ctrl.recovery.status['centering_midpoint_check'] = {}
  lane.ready = lane.active = case != 'fallback'
  lane.weight = .5 if case == 'blend' else 1.
  lane.observed_at = now - .01 if case == 'old_lane' else now
  lane.frame = 1
  lane.stamp = 10.005
  lane.offset = sign*(.01 if case == 'near_center' else .18)
  lane.estimate = -.17*sign if case == 'opposite_estimate' else .17*sign
  if case == 'small_estimate':
    lane.estimate = .10*sign
  if case == 'small_offset':
    lane.offset = .10*sign
  lane.feedforward = sign*(.19 if case == 'bend' else .02)
  lane.goal = lane.lane_goal = .20*sign
  lane.observer_share = 1.
  lane.hysteresis = 'coast' if case == 'coast' else None
  lane.memory.position_support = .5 if case == 'uncertain' else 1.
  lane.memory.pair = None if case == 'no_pair' else (3.27, -lane.offset if case == 'opposite_pair' else lane.offset)
  lane.memory.left_out = 0 if case == 'split' else None
  lane.lines.side = 1 if case == 'single' else 0
  lane.recovery_gain = 1.
  model = road(2 if case == 'old_model' else 1, offset=lane.offset)
  if case == 'weak':
    model.laneLineProbs[1] = .59
  if case == 'noisy':
    model.laneLineStds[2] = .21
  cs.canValid = case != 'invalid'
  cs.leftBlinker = case == 'signal'
  cs.brakePressed = case == 'brake'
  cs.steerFaultTemporary = case == 'fault'
  cs.steeringPressed = case == 'driver'
  ctrl.driver_hold_frames = int(case == 'last_hold')
  if case == 'return':
    ctrl.return_limit = 0.
  # The wheel has delivered 0.10 m/s². Only the steady case is still
  # missing acceleration that should have arrived by this tick.
  ctrl.requested_lateral_accel_buffer[-42] = (.08 if case == 'lag' else .18)*sign
  vm = NS(calc_curvature=lambda angle, v, roll: -.10*sign/v**2)
  params = NS(roll=0., angleOffsetDeg=0.)
  desired = lane.goal/cs.vEgo**2
  if case == 'opposing_error':
    vm.calc_curvature = lambda angle, v, roll: -.23*sign/v**2
  seen = []
  update = ctrl.pid.update

  def observe(*args, **kwargs):
    seen.append(kwargs['freeze_integrator'])
    return update(*args, **kwargs)

  monkeypatch.setattr(ctrl.pid, 'update', observe)
  _, _, log = ctrl.steer(True, cs, now-.003, vm, params, limited, desired, desired, case == 'clipped', .42, None,
                          model, None, case != 'stale', LIMITS)
  assert len(seen) == 1
  return seen[0], log.i, f


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('fresh, exact, limited, expected', [
  (True, True, True, False), (True, True, False, False),
  (True, False, True, True), (False, True, True, True), (False, False, True, True)])
def test_only_a_confirmed_return_clears_the_limit(monkeypatch, sign, fresh, exact, limited, expected):
  frozen, integral, _ = command(monkeypatch, sign, 'steady', limited=limited, fresh=fresh, exact=exact)
  assert frozen == expected
  assert integral == pytest.approx(0. if expected else sign*.000375)


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('case', [
  'lag', 'bend', 'near_center', 'opposite_estimate', 'opposing_error', 'pending', 'motor', 'old_lane', 'single', 'no_pair',
  'weak', 'noisy', 'old_model', 'opposite_pair', 'invalid', 'signal', 'brake', 'fault', 'fallback', 'blend',
  'small_estimate', 'small_offset', 'coast', 'split', 'uncertain', 'stale', 'clipped', 'driver', 'last_hold', 'return', 'high', 'missing_request'])
def test_exact_older_packet_is_insufficient(monkeypatch, sign, case):
  frozen, integral, f = command(monkeypatch, sign, case)
  if case == 'pending':
    assert f.previous_exact and f.blocked_by == 'pending_step'
  assert frozen
  assert integral == 0.


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('case', ['shortfall', 'delivered', 'near_center', 'bend', 'blend', 'opposite', 'opposing_estimate'])
def test_only_discount_predicted_return_not_yet_delivered(monkeypatch, sign, case):
  from openpilot.selfdrive.frogpilot.tests.test_apex_observer import acquire

  # Acquire both markings through the selector, then hold its inputs fixed
  # while replaying a quarter second of already published curvature.
  distance = (.10 if case == 'near_center' else .26)*sign
  c, cs = acquire(monkeypatch, speed=20., offset=distance, setting='uni', count=85)
  lane = c.camry_lane
  assert lane.weight == 1. and lane.memory.pair is not None
  if case == 'blend':
    lane.weight = .5
  road_accel = .20*sign if case == 'bend' else 0.
  requested = -.30*sign if case == 'opposite' else .30*sign
  wheel = requested if case == 'delivered' else 0.
  lane.estimate = -distance if case == 'opposing_estimate' else distance
  lane.prior = requested/cs.vEgo**2
  lane.observer.state[:] = lane.estimate, 0., road_accel, 0.
  lane.observer.commands.clear()
  lane.observer.commands.extend((lane.tick_now-.01*i, requested) for i in range(26, 0, -1))
  lane._goal(wheel)
  assert lane.feedforward == pytest.approx(road_accel, abs=1e-6)
  if case == 'shortfall':
    # A 0.30 m/s² request with a 0.30 s wheel time constant accounts
    # for about 0.024 m/s of motion, versus 0.075 for immediate delivery.
    assert .023 < -sign*lane.projected_rate < .026
    assert .001 < sign*(distance-lane.projected) < .003
  else:
    assert lane.projected_rate == pytest.approx(.25*(road_accel-requested), abs=1e-6)
