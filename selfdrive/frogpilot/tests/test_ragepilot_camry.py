"""Camry centering on a slowdown and the transition back to ordinary steering."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import FrogPilotCamryTorque
from openpilot.selfdrive.controls.lib.ragepilot_camry import DriftLaneReference, RagePilotController, ResponseFilter, ease_buildup
from openpilot.selfdrive.frogpilot.ragepilot import RAGEPILOT_FINGERPRINT
from openpilot.selfdrive.toad_modeld.camry_lane_reference import CamryLaneReference


def fixture():
  tune = NS(kp=1., latAccelFactor=2.35, latAccelOffset=0., friction=.12, steeringAngleDeadzoneDeg=0.)
  cp = NS(carName='toyota', carFingerprint=RAGEPILOT_FINGERPRINT, lateralTuning=NS(which=lambda: 'torque', torque=tune),
          steerLimitTimer=.4, steerActuatorDelay=.12, passive=False)
  cs = NS(steeringPressed=False, steeringTorque=0., steeringTorqueEps=0., steeringRateDeg=0., canValid=True, gearShifter='drive',
          leftBlinker=False, rightBlinker=False, standstill=False, steerFaultTemporary=False, steerFaultPermanent=False,
          leftBlindspot=False, rightBlindspot=False, brakePressed=False, gasPressed=False)
  return cp, cs


def warm(mode='apex'):
  cp, cs = fixture()
  c = RagePilotController(cp, None, mode=mode)
  c.lane.ready = c.lane.active = True
  c.lane.goal = -.05
  f = c.recovery.feedback
  f.fresh_return = f.previous_exact = True
  f.returned_can = 100
  vm = NS(curvature_factor=lambda _: 1./3., sR=14.)
  params = NS(angleOffsetDeg=0., roll=0.)
  def sample(i, fresh=True, mutate=None):
    cs.vEgo = 16.-.02*i
    cs.steeringAngleDeg = .14*i
    now = 10.+i*.01
    f.checked_at, f.output_time = now, now-.004
    if mutate:
      mutate()
    c.prepare(cs, now-.004, now, vm, params, fresh)
  for i in range(20):
    sample(i)
    assert c.travel_deg is None
  sample(20)
  assert c.travel_deg == pytest.approx(.7)
  assert c.error_filter.ease == pytest.approx(.5) and c.error_filter.travel < 0.
  return c, cs, sample


@pytest.mark.parametrize('key', ['steeringPressed', 'leftBlinker', 'rightBlinker', 'steerFaultTemporary', 'steerFaultPermanent',
                                 'brakePressed', 'standstill', 'canValid', 'gearShifter', 'steeringTorqueEps'])
def test_invalid_vehicle_sample_resets(key):
  c, cs, sample = warm()
  setattr(cs, key, {'gearShifter': 'park', 'canValid': False, 'steeringTorqueEps': float('nan')}.get(key, True))
  sample(21)
  assert not c.response.history and c.travel_deg is None and not c.motion and not c.build_share
  assert c.error_filter.update(.10, False) == .10


@pytest.mark.parametrize('case', ['hold', 'ramp', 'stale', 'blocked', 'invalid', 'unpaired', 'inactive', 'wide', 'hysteresis', 'gap'])
def test_handoff_drops_all_adjustments(case):
  c, _, sample = warm()
  f = c.recovery.feedback
  if case == 'hold': c.driver_hold_frames = 2
  if case == 'ramp': c.return_limit = 0.
  if case == 'blocked': f.blocked_by = 'pending_step'
  if case == 'unpaired': f.previous_exact = False
  if case == 'inactive': c.lane.active = False
  if case == 'wide': c.recovery.wide.selected = 1
  if case == 'hysteresis': c.lane.hysteresis = 'confidence'
  sample(24 if case == 'gap' else 21, fresh=case != 'invalid',
         mutate=(lambda: setattr(f, 'output_time', 10.15)) if case == 'stale' else None)
  assert len(c.response.history) <= 1 and c.travel_deg is None
  assert not c.motion and not c.error_filter.ease and not c.error_filter.travel and not c.build_share


@pytest.mark.parametrize('attribute,value', [('rate', .14), ('offset', -.11), ('arc', .26), ('projected', .11)])
def test_bend_or_fast_crossing_has_full_feedback(attribute, value):
  c, _, sample = warm()
  setattr(c.lane, attribute, value)
  sample(21)
  assert c.error_filter.update(-.15, False) == -.15


@pytest.mark.parametrize('sign', [1., -1.])
@pytest.mark.parametrize('travel', [-.20, 0., .20])
def test_single_adjustment_retains_error_direction(sign, travel):
  f = ResponseFilter()
  f.target, f.travel, f.ease = -.05*sign, travel, 1.
  error = f.update(.15*sign, False)
  assert 0. < sign*error < .15
  assert f.update(.15*sign, False) == .15*sign
  assert f.update(0., False) == 0.


def test_wrong_vehicle_rejected():
  cp, _ = fixture()
  cp.carFingerprint = 'other'
  with pytest.raises(ValueError):
    RagePilotController(cp, None)


def test_no_response_leaks_through_torque_reset():
  c, cs, _ = warm()
  c._was_active = True
  c.reset()
  assert not c.response.history and c.motion == 0. and not c.build_share and c.travel_deg is None
  assert c.error_filter.update(.12, False) == .12
  assert isinstance(c, FrogPilotCamryTorque)
  assert not c.yield_to_driver(.2, False, cs, .42)


def buildup(sign=1., **kwargs):
  limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
  values = dict(request=sign*.2, pending=sign*100, returned=sign*90, eps=sign*90, limits=limits,
                share=1., offset=sign*.01, travel=0., desired=-sign*.15, measured=-sign*.04, departure=DriftLaneReference())
  values.update(kwargs)
  return ease_buildup(**values)


@pytest.mark.parametrize('sign', [1., -1.])
def test_buildup_only_trims_increases(sign):
  assert buildup(sign) == sign*102/1500
  assert buildup(sign, request=sign*101/1500) == sign*101/1500
  assert buildup(sign, request=sign*75/1500) == sign*75/1500
  assert buildup(sign, request=-sign*.2) == -sign*.2
  assert buildup(sign, request=0.) == 0.
  assert 102 < round(abs(buildup(sign, offset=-sign*.023))*1500) < 115
  assert 102 < round(abs(buildup(sign, share=.5))*1500) < 115


@pytest.mark.parametrize('override', [
  dict(pending=0), dict(pending=80), dict(pending=300, returned=285), dict(returned=-90), dict(returned=0), dict(returned=84), dict(eps=float('inf')),
  dict(share=0.), dict(share=1.1), dict(share=float('nan')), dict(travel=-.20), dict(travel=.60), dict(travel=float('nan')),
  dict(offset=.03), dict(offset=-.03), dict(desired=.1), dict(measured=0.), dict(measured=.01), dict(desired=float('nan')),
  dict(limits=NS(STEER_DELTA_UP=16, STEER_DELTA_DOWN=25)), dict(limits=NS(STEER_DELTA_UP=15, STEER_DELTA_DOWN=24))
])
def test_buildup_needs_aligned_fresh_evidence(override):
  assert buildup(**override) == .2


@pytest.mark.parametrize('sign', [-1., 1.])
def test_departure_tangent_and_torque_are_coordinated(sign):
  lane = DriftLaneReference()
  lane.offset, lane.duration, lane.share = .015*sign, 40, 1.
  lane.goal = .15*sign
  rate = lane._tracking_rate(.06*sign, 0.)
  assert rate == pytest.approx(.06*sign)
  assert lane.rate_change == pytest.approx(.024*sign)
  # Positive lane motion requires negative Toyota torque.
  assert buildup(-sign, travel=-.4*sign, departure=lane) == pytest.approx(-sign*100/1500)
  assert buildup(-sign, travel=-.4*sign, departure=lane, request=-sign*.04) == -sign*.04
  assert buildup(-sign, travel=-.4*sign, departure=lane, request=sign*.04) == sign*.04
  assert buildup(-sign, travel=-.4*sign, departure=lane, returned=-sign*80) == -sign*.2
  assert buildup(-sign, travel=.4*sign, departure=lane) == -sign*.2


@pytest.mark.parametrize('change', [
  dict(offset=-.02), dict(offset=.04), dict(offset=0.), dict(arc=-.20), dict(duration=19),
  dict(hysteresis='confidence'), dict(share=0.), dict(heading=.135), dict(heading=.01),
  dict(lateral=.065), dict(lateral=-.20),
])
def test_departure_preserves_ordinary_tracking(change):
  lane = DriftLaneReference()
  lane.offset, lane.share, lane.duration = .015, 1., 40
  lane.rate_change = .020
  for key, value in change.items():
    setattr(lane, key, value)
  args = change.get('heading', .060), change.get('lateral', 0.)
  assert lane._tracking_rate(*args) == CamryLaneReference._tracking_rate(lane, *args)
  assert lane.rate_change == 0.


def push_midpoint(l, x):
  l.observed_at += .05
  l.frames.append((l.frames[-1][0]+.05, NS(lane_slope=0., lane_offset=x, lane_width=3.4), 0.))


def smooth_case(sign=1., x=.01, drift=0., width=3.4):
  cp, _ = fixture()
  c = RagePilotController(cp, None)
  l = c.lane
  l.observed_at, l.speed, l.share = 1.35, 15., 1.
  for j in range(8):
    dx = drift*(j-6)*.05
    l.frames.append((1.+j*.05, NS(lane_slope=sign*drift/15., lane_offset=sign*(x+dx), lane_width=width), 0.))
  l.offset = sign*x
  return c


@pytest.mark.parametrize('sign', [-1., 1.])
def test_common_midpoint_shift_is_shared_across_the_same_three_frames(sign):
  l = smooth_case(sign, x=0.).lane
  l.frames[-1][1].lane_offset += sign*.024
  # A new shift has 1/4 weight in the current estimate. The two
  # three-frame windows are 0.25 s apart. Each contributes only once.
  assert l.midpoint.update(l, 15., 0., 0.) == pytest.approx(sign*.006/.25)
  assert l.midpoint.adjustment == pytest.approx(sign*.006)
  assert l.midpoint.update(l, 15., 0., 0.) == pytest.approx(sign*.006/.25)
  assert l.offset == 0. and l.midpoint.near
  # A repeated camera frame has a single weight even as the speed changes.
  l.share = .25
  assert l.midpoint.update(l, 14., 0., 0.) == pytest.approx(sign*.006/.25)
  l.share = 1.
  push_midpoint(l, sign*.024)
  assert l.midpoint.update(l, 15., 0., 0.) == pytest.approx(sign*.018/.25)
  push_midpoint(l, sign*.024)
  l.offset = sign*.024
  assert l.midpoint.update(l, 15., 0., sign*.024/.25) == pytest.approx(sign*.024/.25)
  assert l.midpoint.adjustment == pytest.approx(0.)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_midpoint_alignment_tracks_drift_and_discounts_a_width_change(sign):
  l = smooth_case(sign, drift=.06).lane
  for j, shift in ((0, .004), (5, -.004), (7, .003)):
    t, g, k = l.frames[j]
    g.lane_offset += sign*shift*.06
    l.frames[j] = (t+shift, g, k)
  assert l.midpoint.update(l, 15., sign*.06, sign*.06) == pytest.approx(sign*.06)
  assert l.midpoint.adjustment == pytest.approx(0.)
  # If one boundary alone moved, the width change accounts for the
  # displacement. Keep the heading estimate independent.
  l = smooth_case(sign, x=0.).lane
  for j in range(3):
    l.frames[j][1].lane_width -= .04
    l.frames[j][1].lane_offset -= sign*.02
  assert l.midpoint.update(l, 15., .04*sign, 0.) == pytest.approx(0.)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_midpoint_gradient_hysteresis_and_unmodified_measurement(sign):
  l = smooth_case(sign, x=.05).lane
  l.frames[-1][1].lane_offset += sign*.024
  def update(x):
    l.offset = sign*x
    push_midpoint(l, sign*x)
    for j in range(8):
      l.frames[j][1].lane_offset = sign*(x+(.024 if j == 7 else 0.))
    l.midpoint.update(l, 15., 0., 0.)
    assert l.offset == sign*x
    return abs(l.midpoint.adjustment)
  assert update(.05) == 0.
  assert update(.03) == pytest.approx(.003)
  assert update(.05) == pytest.approx(.001)
  assert update(.06) == 0. and not l.midpoint.near
  assert update(.05) == 0.
  assert update(.01) == pytest.approx(.005)
  old = l.offset
  # The blended midpoint belongs to the earlier goal, kept for replay.
  goal = DriftLaneReference._goal(l, 0.)
  assert l.offset == old
  assert l.projected == pytest.approx(old+sign*.005)
  assert sign*goal > 0.


@pytest.mark.parametrize('bad', ['wide', 'bend', 'missing', 'stale', 'unobserved', 'duplicate', 'fast', 'outside', 'nonfinite'])
def test_midpoint_discards_invalid_history(bad):
  c = smooth_case()
  l = c.lane
  l.frames[-1][1].lane_offset += .02
  l.midpoint.update(l, 15., 0., 0.)
  assert l.midpoint.adjustment > 0.
  if bad == 'wide':
    l.hysteresis = 'width'
  elif bad == 'bend':
    l.arc = .21
  elif bad == 'missing':
    l.frames.pop()
  elif bad == 'stale':
    l.share = 0.
  elif bad == 'unobserved':
    l.observed_at = None
  elif bad == 'duplicate':
    l.frames[-1] = l.frames[-2]
  elif bad == 'outside':
    l.offset = -.07
  elif bad == 'nonfinite':
    l.frames[-1][1].lane_offset = float('nan')
  assert l.midpoint.update(l, 15., .2 if bad == 'fast' else .01, -.031) == -.031
  assert not l.midpoint.near and not l.midpoint.adjustment


def merge_case(sign=1.):
  cp, _ = fixture()
  c = RagePilotController(cp, None)
  l, f = c.lane, c.recovery.feedback
  l.ready = l.active = f.fresh_return = f.previous_exact = True
  l.share, l.offset = 1., sign*.02
  def tick(index, *, pending=120, increase=15, travel=.4, returned=None, demand=None, eps=160, mutate=None):
    now = 2.+index*.01
    limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
    f.latest = (now-.01, sign*pending/1500)
    f.returned_can = sign*(pending if returned is None else returned)
    step = sign*(pending+increase)
    l.observed_at = f.checked_at = now
    f.expected_step, f.output_time = (f.latest, step), now-.004
    if mutate:
      mutate(l, f, limits)
    raw = step if demand is None else sign*demand
    out = c.nearby.revise(l, f, now, travel, raw/1500, step/1500, sign*eps, limits)
    return round(sign*out*1500)
  return c, tick


@pytest.mark.parametrize('sign', [-1., 1.])
def test_nearby_corrections_are_combined_without_queuing_torque(sign):
  c, tick = merge_case(sign)
  assert tick(0, increase=-15) == 105
  assert tick(1, pending=105, returned=120) == 110
  assert c.nearby.adjustment == -10*sign
  assert list(c.nearby.changes) == [-15, 15]
  # Two successive increases now have greater support than the first.
  assert tick(2, pending=110, returned=105) == 118
  for i in range(3, 10):
    assert 120 < tick(i) <= 135
  assert len(c.nearby.changes) == 8
  assert tick(10) == 135 and not c.nearby.adjustment
  assert tick(11, increase=-25) == 95
  assert tick(12, increase=-25, demand=-60) == 95
  assert not c.nearby.changes


@pytest.mark.parametrize('sign', [-1., 1.])
def test_steering_gradient_keeps_a_nonzero_increase_at_center(sign):
  rises = []
  for offset in (0., .01, .02, .03, .04, .05, .06):
    c, tick = merge_case(sign)
    assert tick(0, increase=-15) == 105
    c.lane.offset = sign*offset
    rises.append(tick(1, pending=105, returned=120)-105)
  assert 0 < rises[0] < rises[3] < rises[-1] == 15
  assert sorted(rises) == rises


def test_wheel_travel_hysteresis_uses_two_thresholds():
  c, tick = merge_case()
  tick(0, increase=-20, travel=.18)
  assert tick(1, travel=.18) == 135
  assert tick(2, travel=.25) < 135 and c.nearby.moving
  assert tick(3, travel=.18) < 135 and c.nearby.moving
  assert tick(4, travel=.08) == 135 and not c.nearby.moving
  assert tick(5, travel=.18) == 135
  assert tick(8) == 135 and len(c.nearby.changes) == 1


@pytest.mark.parametrize('field,value', [
  ('previous_exact', False), ('blocked_by', 'feedback'), ('fresh_return', False), ('output_time', None),
  ('output_time', 1.95), ('checked_at', 1.95), ('expected_step', None), ('latest', None), ('returned_can', None),
  ('returned_can', -140), ('returned_can', 85), ('returned_can', 150),
])
def test_merge_requires_an_exact_reachable_pending_step(field, value):
  c, tick = merge_case()
  tick(0, increase=-15)
  assert tick(1, mutate=lambda l, f, limits: setattr(f, field, value)) == 135
  assert not c.nearby.changes


@pytest.mark.parametrize('field,value', [
  ('share', 0.), ('share', float('nan')), ('rate', .14), ('offset', .06), ('projected', -.09),
  ('arc', .2), ('ready', False), ('active', False), ('observed_at', None), ('hysteresis', 'confidence'),
])
def test_merge_clears_when_leaving_the_ordinary_midpoint(field, value):
  c, tick = merge_case()
  tick(0, increase=-15)
  assert tick(1, mutate=lambda l, f, limits: setattr(l, field, value)) == 135
  assert not c.nearby.changes


@pytest.mark.parametrize('case', ['nonfinite', 'eps', 'angle', 'expected', 'limit', 'release', 'opposite', 'zero'])
def test_merge_passes_through_withdrawals_and_invalid_input(case):
  c, tick = merge_case()
  tick(0, increase=-15)
  def mutate(l, f, limits):
    if case == 'limit':
      limits.STEER_DELTA_UP = 16
    if case == 'expected':
      f.expected_step = (f.latest, 133)
  args = dict(nonfinite=dict(travel=float('nan')), eps=dict(eps=float('nan')), angle=dict(travel=None),
              release=dict(increase=-25, demand=0), opposite=dict(demand=-5, increase=-25), zero=dict(pending=0))
  kw = args.get(case, {})
  assert tick(1, mutate=mutate, **kw) == kw.get('pending', 120)+kw.get('increase', 15)
  assert not c.nearby.changes


@pytest.mark.parametrize('sign', [-1., 1.])
def test_final_publication_matches_smoothed_step_on_both_sides(sign):
  c, cs, _ = warm()
  l, f = c.lane, c.recovery.feedback
  now = 10.21
  l.share, l.observed_at, l.offset, l.goal = 1., now, sign*.02, -sign*.17
  f.latest = (now-.01, sign*100/1500)
  f.checked_at, f.output_time, f.returned_can = now, now-.004, sign*100
  cs.steeringTorqueEps = sign*180.
  # The 50 ms reference is sample 16 of the warm-up trajectory.
  cs.steeringAngleDeg = .14*16-.4*sign
  cs.vEgo = 16.-.02*21
  vm = NS(calc_curvature=lambda angle, *_: .04*sign/cs.vEgo**2 if angle else 0., curvature_factor=lambda _: 1./3., sR=14.)
  params = NS(angleOffsetDeg=0., roll=0.)
  limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
  c.recovery.status['centering_midpoint_check'] = {}
  k = -.22*sign/cs.vEgo**2
  c.nearby.side, c.nearby.last = sign, now-.01
  c.nearby.changes.append(-15)
  request, _, log = c.steer(True, cs, now-.004, vm, params, False, k, k, False, .42,
                                 None, None, None, True, limits)
  actual = round(request*1500)
  assert sign*c.raw_steer*1500 > 115
  assert c.nearby.adjustment == -sign*10
  assert actual == sign*105
  assert f.expected_step == (f.latest, actual)
  assert c.recovery.status['centering_midpoint_check']['step_can'] == actual == round(log.output*1500)
  assert f.returned_can == sign*100 and f.latest[1] == sign*100/1500


@pytest.mark.parametrize('bad', ['inactive', 'stale', 'brake', 'fault', 'driver', 'wide', 'reset', 'unobserved'])
def test_controller_forgets_the_group_immediately(bad):
  c, cs, _ = warm()
  l, f = c.lane, c.recovery.feedback
  now = 10.21
  l.share, l.observed_at = 1., now
  c.nearby.side, c.nearby.last = 1., now-.01
  c.nearby.changes.append(-15)
  l.midpoint.near, l.midpoint.adjustment = True, .003
  if bad == 'reset':
    c._reset_history()
    assert not l.midpoint.near and not l.midpoint.adjustment
  else:
    f.latest = (now-.01, 100/1500)
    f.checked_at, f.output_time = now, now-.004
    cs.brakePressed = bad == 'brake'
    cs.steeringPressed, cs.steerFaultPermanent = bad == 'driver', bad == 'fault'
    if bad == 'wide':
      c.recovery.wide.selected = 1
    c.recovery.status['centering_midpoint_check'] = {}
    vm = NS(calc_curvature=lambda *_: 0.)
    params = NS(angleOffsetDeg=0., roll=0.)
    limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
    if bad == "unobserved":
      l.observed_at = None
    c.steer(bad != 'inactive', cs, now-.004, vm, params, False, 0., 0., False, .42,
            None, None, None, bad != 'stale', limits)
  assert not c.nearby.changes and not c.nearby.moving and not c.nearby.adjustment
  assert not l.midpoint.adjustment and not l.midpoint.near


def test_rejected_frame_cannot_restart_until_camera_advances():
  l = smooth_case().lane
  l.frames[-1][1].lane_offset += .024
  assert l.midpoint.update(l, 15., 0., 0.) > 0.
  l.share = 0.
  assert l.midpoint.update(l, 15., 0., 0.) == 0.
  l.share = 1.
  assert l.midpoint.update(l, 15., 0., 0.) == 0.
  assert not l.midpoint.near and not l.midpoint.adjustment
  push_midpoint(l, .010)
  assert l.midpoint.update(l, 15., 0., 0.) > 0.
  assert l.midpoint.near and l.midpoint.adjustment > 0.


@pytest.mark.parametrize('sign', [-1., 1.])
def test_bounded_blend_never_adds_a_rise_or_delays_a_release(sign):
  c, tick = merge_case(sign)
  # Vary the positions, prior steps and wheel speed independently.
  for j in range(420):
    c.lane.offset = sign*((j*7)%13-6)*.009
    change = (j*19)%41-25
    pending = 90+(j*13)%120
    result = tick(j, pending=pending, returned=pending, increase=change, travel=((j*23)%31-15)*.06)
    if change > 0:
      assert pending < result <= pending+change
    else:
      assert result == pending+change and not c.nearby.adjustment


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('stop', ['gas', 'override', 'stale', 'fault', 'signal', 'disable', 'brake', 'lane', 'steady', 'passive'])
@pytest.mark.parametrize('mode', ['pulse', 'apex'])
def test_controls_runs_one_cycle_per_return_and_clears_motion(monkeypatch, sign, stop, mode):
  import json
  import math

  from openpilot.selfdrive.car import apply_meas_steer_torque_limits
  from openpilot.selfdrive.controls import controlsd
  from openpilot.selfdrive.frogpilot.tests.test_camry_lane_reference import LIMITS, lane, setup
  from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import camry_packet

  c, cs = setup()
  c.CP, _ = fixture()
  c.CP.minSteerSpeed, c.CP.notCar, c.CP.openpilotLongitudinalControl = 0., False, False
  c.LaC = RagePilotController(c.CP, None, mode=mode)
  c.starpilot_path_recovery, c.camry_lane = c.LaC.recovery, c.LaC.lane
  c.camry_torque_limits = LIMITS
  c.joystick_mode = c.use_old_long = c.enabled = False
  c.active = True
  c.last_steering_pressed_frame = 0
  c.VM = NS(update_params=lambda *_: None, calc_curvature=lambda angle, *_: angle/42., curvature_factor=lambda _: 1./3., sR=14.)
  c.events = NS(contains=lambda *_: False)
  c.CI = NS(get_pid_accel_limits=lambda *_: (-2., 1.))
  c.LoC = NS(long_control_state=0, reset=lambda: None, update=lambda *a, **kw: 0.)
  c.v_cruise_helper = NS(v_cruise_kph=60.)
  c._publish_ragepilot_stop_go_status = c._publish_ragepilot_steering_status = lambda *_: None
  c.frogpilot_toggles.sport_plus = c.frogpilot_toggles.force_auto_tune = False
  c.frogpilot_toggles.use_custom_steer_friction = c.frogpilot_toggles.use_custom_lat_accel_factor = False
  c.sm.seen = c.sm.alive = c.sm.valid = dict(liveDelay=True)
  c.sm.update(liveDelay=NS(lateralDelay=.32), liveTorqueParameters=NS(useParams=False),
              liveParameters=NS(roll=0., stiffnessFactor=1., steerRatio=14., angleOffsetDeg=0.),
              longitudinalPlan=NS(aTarget=0., shouldStop=False, hasLead=False, speeds=[]),
              frogpilotPlan=NS(lateralCheck=True, forcingStop=False),
              frogpilotCarState=NS(alwaysOnLateralEnabled=False, pauseLateral=False, pauseLongitudinal=False, trafficMode=False))
  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: now))
  returns, sent, observed = [0, 0], 0, []
  for i in range(91):
    now = 10.+i*.01
    c.sm.frame = i
    c.camry_driver_time = now-.003
    c.sm.logMonoTime = dict(modelV2=round((9.995+i//5*.05)*1e9), carOutput=round((now-.004)*1e9),
                            liveCalibration=round((now-.2)*1e9), liveLocationKalman=round((now-.02)*1e9))
    demand = returns[-2]
    sent = apply_meas_steer_torque_limits(demand, sent, cs.steeringTorqueEps, LIMITS)
    output = camry_packet(sent)
    output.toadPilotHighTorqueTargetCan = demand
    c.sm['carOutput'].actuatorsOutput = output
    m = lane(i//5, offset=sign*(.018+.001*math.sin(i//5)))
    m.meta.laneChangeDirection = 'none'
    c.sm['modelV2'] = m
    cs.vEgo = 16. if stop == 'steady' else 16.-.02*i
    cs.steeringAngleDeg = -sign*.16*max(i-61, 0)
    if i == 90:
      cs.steeringPressed, cs.gasPressed, cs.brakePressed = stop == 'override', stop == 'gas', stop == 'brake'
      cs.steerFaultTemporary, cs.rightBlinker = stop == 'fault', stop == 'signal'
      if stop == 'disable':
        c.active = False
      if stop == 'passive':
        c.CP.passive = True
        c.sm['frogpilotCarState'].alwaysOnLateralEnabled = True
      if stop == 'stale':
        c.camry_driver_time = None
      if stop == 'lane':
        m.laneLineProbs[1] = .1
    cc, pid = c.state_control(cs)
    if c.CP.passive:
      assert not (cc.enabled or cc.latActive or cc.longActive)
      assert cc.actuators.steer == 0.
    request = cc.actuators.steer
    returns.append(round(request*1500))
    f = c.starpilot_path_recovery.feedback
    if c.camry_lane.active:
      assert f.previous_exact and f.returned_can == sent
      if f.expected_step:
        assert f.expected_step == (f.latest, returns[-1])
      assert request == pytest.approx(pid.output)
    f.record(now+.001, request, cc.latActive)
    c.steer_limited = abs(request-output.steer) > .01
    if c.LaC.error_filter.applied:
      observed.append(i)
      assert i >= 65 and c.camry_lane.active
      json.dumps(c.starpilot_path_recovery.status, allow_nan=False)
  if stop == 'steady':
    assert not observed and not c.LaC.motion and c.camry_lane.active
  elif stop == 'gas' and mode == 'apex':
    # Apex steers through an accelerator press without losing its state.
    assert observed[-1] >= 90 and c.camry_lane.active and c.LaC.response.history
  else:
    assert observed and observed[-1] == 89
    assert not c.camry_lane.active and not c.LaC.response.history and not c.LaC.nearby.changes
    assert c.LaC.travel_deg is None and not c.LaC.motion and not c.LaC.error_filter.applied


@pytest.mark.parametrize('sign', [-1., 1.])
def test_no_preferred_direction_at_zero_demand(sign):
  c, cs, sample = warm()
  def move(target):
    c.lane.goal = target*sign
    cs.steeringAngleDeg = .14*16-.75*sign
  sample(21, mutate=lambda: move(0.))
  assert c.error_filter.ease == pytest.approx(.5)
  for target, expected in [(-.04, .5), (0., .5), (.01, .6875), (.04, 1.)]:
    c, cs, sample = warm()
    sample(21, mutate=lambda: move(target))
    assert c.error_filter.ease == pytest.approx(expected)


@pytest.mark.parametrize('decel,travel,expected', [(0., .8, 0.), (.9, .8, 0.), (2., .5, 0.), (2., .60, 0.), (2., .65, 0.), (2., .70, .5),
                                                   (2., .75, 1.), (1.25, .75, .5)])
def test_only_slowdowns_with_confirmed_wheel_motion(decel, travel, expected):
  c, cs, sample = warm()
  c.motion = 0.
  def update():
    cs.vEgo = 15.98-.2*decel
    cs.steeringAngleDeg = .14*16+travel
  sample(21, mutate=update)
  assert c.error_filter.ease == pytest.approx(expected)
  if decel <= 1.25 or travel <= .65:
    assert c.build_share == 0.


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('arc, weight', [(.0, 1.), (.03, 1.), (.045, .5), (.06, 0.), (.15, 0.)])
def test_rapid_wheel_travel_only_starts_easing_on_a_straight(sign, arc, weight):
  c, cs, sample = warm(mode='pulse')
  assert c.lane.bend_entry
  c.motion = 0.
  c.lane.arc = sign * arc
  sample(21, mutate=lambda: setattr(cs, 'steeringAngleDeg', .14*16+.8))
  assert c.error_filter.ease == pytest.approx(weight)
  assert c.build_share == pytest.approx(weight)
  if not weight:
    assert not c.motion and not c.error_filter.travel


def test_slowdown_easing_fades_on_little_motion_and_exits_on_bend():
  c, _, sample = warm()
  c.lane.arc = .06
  sample(21)
  assert c.motion == pytest.approx(.48)
  c.lane.arc = .12
  sample(22)
  assert not c.motion and not c.error_filter.ease and not c.build_share


@pytest.mark.parametrize('mode', ['apex', 'pulse'])
@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('arc_can, allowance', [(0, 100), (-200, 100), (200, 250), (450, 350)])
def test_inside_bend_allows_only_matching_near_arc_torque(mode, sign, arc_can, allowance):
  c, cs, _ = warm(mode)
  lane, f = c.lane, c.recovery.feedback
  # The preview is still turning even when the road at the car is straight.
  # At the old 100 CAN floor a supported bend can take one more Toyota step.
  lane.offset, lane.arc = sign*.12, -sign*.45
  lane.near_arc = -sign*arc_can*c.torque_params.latAccelFactor/1500
  f.latest, f.returned_can = (10.20, sign*100/1500), sign*100
  f.checked_at, f.output_time = 10.21, 10.206
  c.recovery.status['centering_midpoint_check'] = {}
  vm = NS(calc_curvature=lambda *_: 0., curvature_factor=lambda _: 1./3., sR=14.)
  params = NS(angleOffsetDeg=0., roll=0.)
  limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
  k = -sign*.6/cs.vEgo**2
  request, _, _ = c.steer(True, cs, 10.206, vm, params, False, k, k, False, .42, None, None, None, True, limits)
  check = c.recovery.status['centering_midpoint_check']
  assert sign*check['raw_can'] > allowance
  assert check['allowance_can'] == allowance
  assert check['limited_can'] == check['raw_can'] - sign*allowance
  assert round(request*1500) == check['step_can'] == sign*min(115, allowance)
  assert f.expected_step == (f.latest, check['step_can'])
