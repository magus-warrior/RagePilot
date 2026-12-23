"""RAGE Pilot replay experiments must leave vehicle-facing control unchanged."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.frogpilot_camry_torque import FrogPilotCamryTorque
from openpilot.selfdrive.frogpilot.tests.test_camry_lane_reference import lane as lane_model
from openpilot.selfdrive.frogpilot.toadpilot import TOADPILOT_FINGERPRINT
from openpilot.selfdrive.toad_modeld.camry_lane_reference import CamryLaneReference
from openpilot.tools.ragepilot_controller import DriftLaneReference, RagePilotController, ResponseFilter, WheelResponse, ease_approach, ease_buildup


def fixture():
  tune = NS(kp=1., latAccelFactor=2.35, latAccelOffset=0., friction=.12, steeringAngleDeadzoneDeg=0.)
  cp = NS(carName='toyota', carFingerprint=TOADPILOT_FINGERPRINT, lateralTuning=NS(which=lambda: 'torque', torque=tune),
          steerLimitTimer=.4, steerActuatorDelay=.12)
  cs = NS(steeringPressed=False, steeringTorque=0., steeringTorqueEps=0., steeringRateDeg=0., canValid=True, gearShifter='drive',
          leftBlinker=False, rightBlinker=False, standstill=False, steerFaultTemporary=False, steerFaultPermanent=False,
          leftBlindspot=False, rightBlindspot=False, brakePressed=False, gasPressed=False)
  return cp, cs


def warm(**options):
  cp, cs = fixture()
  c = RagePilotController(cp, None, **options)
  c.lane.ready = c.lane.active = True
  c.lane.goal = -.05
  f = c.recovery.feedback
  f.fresh_return = f.previous_exact = True
  f.returned_can = 100
  vm = NS(curvature_factor=lambda _: 1./3., sR=14.)
  params = NS(angleOffsetDeg=0., roll=0.)
  def sample(i, fresh=True, mutate=None):
    cs.vEgo = 16.-.02*i
    cs.steeringAngleDeg = .12*i
    now = 10.+i*.01
    f.checked_at, f.output_time = now, now-.004
    if mutate:
      mutate()
    c.prepare(cs, now-.004, now, vm, params, fresh)
  for i in range(20):
    sample(i)
    assert c.travel_deg is None
  sample(20)
  assert c.travel_deg == pytest.approx(.6)
  assert c.error_filter.ease == 1. and c.error_filter.travel < 0.
  return c, cs, sample


@pytest.mark.parametrize('key', ['steeringPressed', 'leftBlinker', 'rightBlinker', 'steerFaultTemporary', 'steerFaultPermanent',
                                 'brakePressed', 'gasPressed', 'standstill', 'canValid', 'gearShifter', 'steeringTorqueEps'])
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


def test_forecast_uses_latest_return_and_exact_history():
  weights = [0.]*60
  weights[46], weights[48] = .5, 1.
  response = WheelResponse(weights)
  for i in range(21):
    change = response.observe(i*.01, i*.01, 17.5, 0., 0., 0., 0., 0., 0., i)
    assert change == (12. if i == 20 else None)
  assert response.observe(.20, .20, 17.5, 0., 0., 0., 0., 0., 0., 0.) is None
  assert len(response.history) == 1


@pytest.mark.parametrize('weights', [[], [0.]*59, [float('nan')]*60, [0.]*61])
def test_malformed_fit(weights):
  with pytest.raises(ValueError):
    WheelResponse(weights)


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


def approach(sign=1., **kwargs):
  limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
  values = dict(request=sign*.20, pending=sign*120, returned=sign*108, eps=sign*110, limits=limits,
                motion=1., angular_rate=sign*25., gain=.06, factor=1.65, error=-sign*.05, reference=sign*30)
  values.update(kwargs)
  return ease_approach(**values)


@pytest.mark.parametrize('sign', [1., -1.])
def test_predicted_crossing_releases_up_to_one_step(sign):
  # The remaining margin is smaller than projected travel, so unwind now.
  step = round(sign*approach(sign)*1500)
  assert step == 95
  assert approach(sign, request=sign*121/1500) == sign*95/1500
  assert approach(sign, motion=.5) == sign*108/1500
  assert approach(sign, pending=2*sign, returned=2*sign, reference=0.)*sign > 0.
  assert approach(sign, request=sign*85/1500) == sign*85/1500
  assert approach(sign, request=-sign*.15) == -sign*.15
  assert approach(sign, request=0.) == 0.
  # Greater distance than projected travel gets the original request.
  assert approach(sign, error=-sign*.40) == sign*.20


@pytest.mark.parametrize('override', [
  dict(pending=0), dict(pending=-120), dict(returned=-108), dict(returned=20), dict(reference=140, angular_rate=.5),
  dict(motion=0.), dict(motion=2.), dict(motion=float('nan')), dict(error=0.), dict(error=.05),
  dict(angular_rate=-25.), dict(angular_rate=float('inf')), dict(gain=0.), dict(factor=-1.),
  dict(angular_rate=1., reference=119), dict(eps=float('nan')),
])
def test_prediction_requires_aligned_reachable_increase(override):
  assert approach(**override) == .20


def test_no_double_forecast():
  cp, _ = fixture()
  assert not RagePilotController(cp, None).predictive
  with pytest.raises(ValueError):
    RagePilotController(cp, None, [0.]*60, predictive=True)


@pytest.mark.parametrize('driver', [False, True])
def test_predictive_steer_uses_frogpilot_driver_hold(driver):
  cp, cs = fixture()
  c = RagePilotController(cp, None, predictive=True)
  cs.steeringTorque = 180.
  cs.steeringPressed = driver
  cs.steeringAngleDeg = 0.
  cs.vEgo = 16.
  vm = NS(calc_curvature=lambda *args: 0.)
  params = NS(angleOffsetDeg=0., roll=0.)
  # There is no active lane in this call, so no history may be consumed.
  steer, _, _, _ = c.steer(True, cs, 1., 1.003, vm, params, False, .001, .001, False, .42,
                            None, None, None, True, None)
  assert not c.response.history
  if driver:
    assert steer == 0. and c.driver_hold_frames > 0
  else:
    assert steer < 0.


def buildup(sign=1., **kwargs):
  limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
  values = dict(request=sign*.2, pending=sign*100, returned=sign*90, eps=sign*90, limits=limits,
                share=1., offset=sign*.01, travel=0., desired=-sign*.15, measured=-sign*.04)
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


def test_buildup_requires_opt_in_and_measured_travel():
  cp, _ = fixture()
  assert not RagePilotController(cp, None).buildup
  with pytest.raises(ValueError):
    RagePilotController(cp, None, [0.]*60, buildup=True)
  with pytest.raises(ValueError):
    RagePilotController(cp, None, predictive=True, buildup=True)


@pytest.mark.parametrize('enabled,gas', [(False, False), (True, False), (True, True)])
def test_buildup_before_wheel_motion_and_gas_handoff(enabled, gas):
  c, cs, sample = warm(buildup=enabled)
  f = c.recovery.feedback
  # Finish warming the 200 ms window at a steady angle, then issue a
  # fresh request. The pending command is one publication ahead.
  for i in range(21, 77):
    sample(i, mutate=lambda: setattr(cs, 'steeringAngleDeg', 2.4))
  assert c.build_share == 1. and not c.motion
  now = 10.77
  f.checked_at, f.output_time, f.latest = now, now-.004, (now-.01, 110/1500)
  cs.vEgo = 16.-.02*77
  cs.steeringTorqueEps = 120.
  cs.gasPressed = gas
  vm = NS(calc_curvature=lambda angle, *_: .04/cs.vEgo**2 if angle else 0.)
  params = NS(angleOffsetDeg=0., roll=0.)
  limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
  c.recovery.status['centering_midpoint_check'] = {}
  k = -.20/cs.vEgo**2
  steer, _, _, raw = c.steer(True, cs, now-.004, now, vm, params, False, k, k, False, .42,
                              None, None, None, True, limits)
  assert raw*1500 > 125
  if gas:
    assert steer == pytest.approx(raw)
  else:
    assert round(steer*1500) == (112 if enabled else 125)
  assert bool(c.preview_delta_can) == (enabled and not gas)
  if gas:
    assert not c.build_share and not c.response.history


@pytest.mark.parametrize('decel,eligible', [(0., False), (.9, False), (1.25, False), (1.6, True), (2., True)])
def test_buildup_is_specific_to_firm_deceleration(decel, eligible):
  c, cs, sample = warm(buildup=True)
  for i in range(21, 43):
    sample(i, mutate=lambda: setattr(cs, 'vEgo', 16.-decel*i*.01))
  assert bool(c.build_share) == eligible
  assert 0. <= c.build_share <= 1.
  sample(43, fresh=False)
  assert not c.build_share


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


@pytest.mark.parametrize('sign', [-1., 1.])
def test_early_approach_requires_consistent_evidence(sign):
  lane = DriftLaneReference()
  lane.duration, lane.goal, lane.offset = 12, sign*.01, -sign*.04
  lane.heading_speed, lane.rate = sign*.065, sign*.039
  history = [(i*.01, 15.-.01*i) for i in range(10)]
  args = sign*.07, sign*.12
  assert lane.approach_share(history, *args) == pytest.approx(.4)
  assert lane.approach_share(history[:4], *args) == 0.
  assert lane.approach_share(history, *args[::-1]) == 0.
  assert lane.approach_share(history, -args[0], args[1]) == 0.
  assert lane.approach_share(history, args[0], float('nan')) == 0.
  assert lane.approach_share([(t, 15.) for t, _ in history], *args) == 0.
  for key, invalid in [('offset', 0.), ('rate', -sign*.04), ('goal', -sign*.10), ('heading_speed', 0.),
                       ('rate', sign*.09), ('duration', 30), ('hysteresis', 'width'), ('arc', .2)]:
    old = getattr(lane, key)
    setattr(lane, key, invalid)
    assert lane.approach_share(history, *args) == 0.
    setattr(lane, key, old)


@pytest.mark.parametrize('age,observed,expected', [(.01, True, .75), (.04, True, 0.), (.01, False, 0.), (-.01, True, 0.)])
def test_drift_consumes_only_the_previous_sample(monkeypatch, age, observed, expected):
  lane = DriftLaneReference()
  lane.slowdown, lane.active = (1.-age, .75), True
  monkeypatch.setattr(CamryLaneReference, 'choose', lambda *args, **kwargs: 0.)
  lane.choose(None, 15., .98, 1., None, observed=observed)
  assert lane.share == expected and lane.slowdown is None
  lane.choose(None, 15., .98, 1.01, None, observed=True)
  assert lane.share == 0.


@pytest.mark.parametrize('handoff', ['gas', 'pressed', 'blink', 'brake', 'inactive', 'stale', 'unobserved', 'clipped', 'changed',
                                     'unpaired', 'wide', 'fault', 'not_current', 'reset'])
def test_coordinated_handoff_forgets_motion(handoff):
  c, cs, _ = warm(coordinated=True)
  assert c.buildup and c.coordinated
  l, f = c.lane, c.recovery.feedback
  now = 10.21
  l.slowdown, l.observed_at, l.rate_change, l.share = (now-.01, .9), now, -.02, .9
  if handoff == 'reset':
    c._reset_history()
    assert l.observed_at is None and not l.rate_change and not l.share
  else:
    f.checked_at, f.output_time, f.latest = now, now-.004, (now-.01, 110/1500)
    cs.steeringAngleDeg = 2.52
    cs.steeringTorqueEps = 120.
    cs.gasPressed, cs.brakePressed = handoff == 'gas', handoff == 'brake'
    cs.leftBlinker, cs.steeringPressed = handoff == 'blink', handoff == 'pressed'
    cs.steerFaultTemporary = handoff == 'fault'
    f.previous_exact = handoff != 'unpaired'
    if handoff == 'wide':
      c.recovery.wide.selected = 1
    if handoff == 'not_current':
      l.observed_at = now-.01
    c.recovery.status['centering_midpoint_check'] = {}
    vm = NS(calc_curvature=lambda angle, *_: .04/cs.vEgo**2 if angle else 0.)
    params = NS(angleOffsetDeg=0., roll=0.)
    limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
    k = -.20/cs.vEgo**2
    c.steer(handoff != 'inactive', cs, now-.004, now, vm, params, False, k, 0. if handoff == 'changed' else k,
            handoff == 'clipped', .42, None, None, None, handoff != 'stale', limits, observed=handoff != 'unobserved')
  assert l.slowdown is None
  assert not c.response.history and not c.build_share and not c.preview_delta_can and not c.motion


def test_coordinated_requires_opt_in_and_measured_angles():
  cp, _ = fixture()
  assert not RagePilotController(cp, None).coordinated
  assert type(RagePilotController(cp, None, buildup=True).lane) is CamryLaneReference
  with pytest.raises(ValueError):
    RagePilotController(cp, None, [0.]*60, coordinated=True)
  with pytest.raises(ValueError):
    RagePilotController(cp, None, predictive=True, coordinated=True)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_one_approach_adjustment_before_the_travel_window(sign):
  cp, cs = fixture()
  cs.steeringAngleDeg, cs.steeringTorqueEps = -sign, -sign*80
  vm = NS(calc_curvature=lambda angle, *_: -sign*.12/cs.vEgo**2 if angle else 0.)
  params = NS(angleOffsetDeg=0., roll=0.)
  limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
  results = []
  for observed in (True, False):
    c = RagePilotController(cp, None, coordinated=True)
    lane, f = c.lane, c.recovery.feedback
    lane.ready = lane.active = f.previous_exact = f.fresh_return = True
    lane.offset, lane.goal, lane.rate, lane.heading_speed = -sign*.04, sign*.01, sign*.039, sign*.065
    f.returned_can, f.latest = -sign*80, (1., -sign*80/1500)
    c.recovery.status['centering_midpoint_check'] = {}
    for i in range(10):
      now, cs.vEgo = 1.+.01*i, 15.-.01*i
      f.checked_at, f.output_time = now, now-.004
      lane.duration, lane.observed_at = i+1, now
      k = sign*.07/cs.vEgo**2
      _, _, log, _ = c.steer(True, cs, now-.004, now, vm, params, False, k, k, False, .42,
                              None, None, None, True, limits, observed=observed)
    assert c.travel_deg is None and c.build_share == 0.
    assert bool(c.error_filter.applied) == observed
    results.append(log.error)
  assert 0. < abs(results[0]) < abs(results[1])
  assert results[0]*results[1] > 0.


def entry_case(sign=1., *, offset=.27, turn=.05, wheel=.14, previous=.126, pending=150, returned=150,
               observed=True, paired=True, blocked=False, age=.004, coordinated=False):
  cp, _ = fixture()
  c = RagePilotController(cp, None, entry=True, coordinated=coordinated)
  f = c.recovery.feedback
  f.can_keep_observation = f.fresh_return = f.previous_exact = True
  f.returned_can = sign*returned
  def tick(i, stamp, now, *, fresh=True, matched=True, limited=False):
    m = lane_model(i, offset=sign*offset, k=sign*turn/16**2, width=3.4)
    f.latest, f.checked_at, f.output_time = (now-.01, sign*pending/1500), now, now-age
    return c.lane.choose(m, 16., stamp, now, c.recovery, ready=True, paired=matched, blocked=limited,
                         previous=sign*previous/16**2, measured=sign*wheel/16**2, fallback=0., observed=fresh)
  for i in range(8):
    now = 2.+i*.05
    tick(i, now-.005, now, fresh=observed, matched=paired, limited=blocked)
  return c, tick


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('coordinated', [False, True])
def test_bend_entry_keeps_arc_and_eases_only_extra_turn(sign, coordinated):
  c, tick = entry_case(sign, coordinated=coordinated)
  l = c.lane
  assert c.entry and c.coordinated == coordinated and l.active and l.duration == 1
  assert l.entry_weight == pytest.approx(sign)
  assert sign*l.entry_adjustment > .15
  assert sign*l.goal == pytest.approx(.05+.30*.27, abs=.002)
  assert sign*l.arc <= sign*l.goal < sign*(l.entry_adjustment+l.goal)
  assert l.feedback is None and l.prior_turn is None
  tick(7, 2.345, 2.36, matched=False)
  assert not l.active and not l.entry_weight and not l.entry_adjustment


@pytest.mark.parametrize('case', [
  dict(offset=.14), dict(offset=.36), dict(turn=-.05), dict(turn=.20), dict(previous=.06),
  dict(previous=.09), dict(wheel=.19), dict(pending=0), dict(pending=-100), dict(returned=-150),
  dict(observed=False), dict(paired=False), dict(blocked=True), dict(age=.020), dict(age=-.001),
])
def test_entry_needs_two_lines_matching_turn_and_fresh_opposing_effort(case):
  c, _ = entry_case(**case)
  assert not c.lane.entry_weight and not c.lane.entry_adjustment


def test_entry_never_restarts_from_an_interpolated_takeover():
  c, tick = entry_case(observed=False)
  tick(7, 2.345, 2.36)
  assert c.lane.active and not c.lane.entry_weight and not c.lane.entry_adjustment


def test_entry_with_recorder_gap_and_reset():
  c, tick = entry_case()
  l = c.lane
  for now in (2.36, 2.37):
    tick(7, 2.345, now, fresh=False)
    assert l.active and l.entry_weight and not l.entry_adjustment
  tick(7, 2.345, 2.38)
  assert l.active and l.entry_adjustment
  tick(8, 2.395, 2.42)
  assert l.active and not l.entry_weight and not l.entry_adjustment
  c, _ = entry_case()
  c._reset_history()
  assert not c.lane.entry_weight and not c.lane.entry_adjustment and c.lane.entry_last is None


def test_entry_fades_out_once_and_stays_out():
  c, tick = entry_case()
  l = c.lane
  effect = []
  for j in range(1, 100):
    tick(7+j//5, 2.345+.05*(j//5), 2.35+.01*j)
    assert l.active
    effect.append(l.entry_adjustment)
  assert effect[55] > effect[68] > effect[80] > 0.
  assert not any(effect[84:]) and not l.entry_weight


def test_entry_requires_opt_in():
  cp, _ = fixture()
  assert not RagePilotController(cp, None).entry
  assert not RagePilotController(cp, None, coordinated=True).entry


def push_midpoint(l, x):
  l.observed_at += .05
  l.frames.append((l.frames[-1][0]+.05, NS(lane_slope=0., lane_offset=x, lane_width=3.4), 0.))


def smooth_case(sign=1., x=.01, drift=0., width=3.4):
  cp, _ = fixture()
  c = RagePilotController(cp, None, midpoint=True)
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
  goal = l._goal(0.)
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


def merge_case(sign=1., **kwargs):
  cp, _ = fixture()
  c = RagePilotController(cp, None, combine=True, **kwargs)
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


def test_combination_and_midpoint_are_independent_of_entry():
  cp, _ = fixture()
  for midpoint in (False, True):
    for combine in (False, True):
      for entry in (False, True):
        c = RagePilotController(cp, None, midpoint=midpoint, combine=combine, entry=entry)
        assert c.coordinated == (midpoint or combine)
        assert bool(c.nearby) == combine and c.entry == entry
        assert bool(getattr(c.lane, 'midpoint', False)) == midpoint
  with pytest.raises(ValueError):
    RagePilotController(cp, None, [0.]*60, midpoint=True)
  with pytest.raises(ValueError):
    RagePilotController(cp, None, predictive=True, combine=True)


@pytest.mark.parametrize('sign', [-1., 1.])
def test_final_publication_matches_smoothed_step_on_both_sides(sign):
  c, cs, _ = warm(midpoint=True, combine=True)
  l, f = c.lane, c.recovery.feedback
  now = 10.21
  l.share, l.observed_at, l.offset, l.goal = 1., now, sign*.02, -sign*.17
  f.latest = (now-.01, sign*100/1500)
  f.checked_at, f.output_time, f.returned_can = now, now-.004, sign*100
  cs.steeringTorqueEps = sign*180.
  # The 50 ms reference is sample 16 of the warm-up trajectory.
  cs.steeringAngleDeg = .12*16-.4*sign
  cs.vEgo = 16.-.02*21
  vm = NS(calc_curvature=lambda angle, *_: .04*sign/cs.vEgo**2 if angle else 0., curvature_factor=lambda _: 1./3., sR=14.)
  params = NS(angleOffsetDeg=0., roll=0.)
  limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
  c.recovery.status['centering_midpoint_check'] = {}
  k = -.22*sign/cs.vEgo**2
  c.nearby.side, c.nearby.last = sign, now-.01
  c.nearby.changes.append(-15)
  request, _, log, raw = c.steer(True, cs, now-.004, now, vm, params, False, k, k, False, .42,
                                 None, None, None, True, limits)
  actual = round(request*1500)
  assert sign*raw*1500 > 115
  assert c.nearby.adjustment == -sign*10
  assert actual == sign*105
  assert f.expected_step == (f.latest, actual)
  assert c.recovery.status['centering_midpoint_check']['step_can'] == actual == round(log.output*1500)
  assert f.returned_can == sign*100 and f.latest[1] == sign*100/1500


@pytest.mark.parametrize('bad', ['inactive', 'stale', 'gas', 'brake', 'fault', 'driver', 'wide', 'reset', 'unobserved'])
def test_controller_forgets_the_group_immediately(bad):
  c, cs, _ = warm(midpoint=True, combine=True)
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
    cs.gasPressed, cs.brakePressed = bad == 'gas', bad == 'brake'
    cs.steeringPressed, cs.steerFaultPermanent = bad == 'driver', bad == 'fault'
    if bad == 'wide':
      c.recovery.wide.selected = 1
    c.recovery.status['centering_midpoint_check'] = {}
    vm = NS(calc_curvature=lambda *_: 0.)
    params = NS(angleOffsetDeg=0., roll=0.)
    limits = NS(STEER_MAX=1500, STEER_ERROR_MAX=350, STEER_DELTA_UP=15, STEER_DELTA_DOWN=25)
    c.steer(bad != 'inactive', cs, now-.004, now, vm, params, False, 0., 0., False, .42,
            None, None, None, bad != 'stale', limits, observed=bad != 'unobserved')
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


@pytest.mark.parametrize('options', [
  dict(predictive=True), dict(buildup=True), dict(coordinated=True),
  dict(midpoint=True), dict(combine=True), dict(weights=[0.]*60),
])
def test_isolated_bend_rejects_mixed_feedback(options):
  cp, _ = fixture()
  with pytest.raises(ValueError, match='wheel_response'):
    RagePilotController(cp, None, entry=True, wheel_response=False, **options)


@pytest.mark.parametrize('entry', [False, True])
def test_stock_feedback_preserves_error_during_a_slowdown(entry):
  cp, cs = fixture()
  c = RagePilotController(cp, None, entry=entry, wheel_response=False)
  stock = FrogPilotCamryTorque(cp, None)
  c.lane.ready = c.lane.active = True
  c.lane.goal = -.05
  f = c.recovery.feedback
  f.fresh_return = f.previous_exact = True
  f.returned_can = 100
  vm = NS(curvature_factor=lambda _: 1./3., sR=14.)
  params = NS(angleOffsetDeg=0., roll=0.)
  for i in range(35):
    now = 10.+i*.01
    cs.vEgo = 16.-.02*i
    cs.steeringAngleDeg = .12*i
    f.checked_at, f.output_time = now, now-.004
    c.prepare(cs, now-.004, now, vm, params, True)
    error = -.15 if i < 26 else .10
    assert c.error_filter.update(error, True) == stock.error_filter.update(error, True)
    assert not c.error_filter.applied and not c.motion and not c.response.history
  c._reset_history()
  assert not c.wheel_response and c.entry == entry


@pytest.mark.parametrize('sign', [1., -1.])
def test_bend_only_changes_lane_goal_with_standard_feedback(sign):
  cp, _ = fixture()
  c = RagePilotController(cp, None, entry=True, wheel_response=False)
  f = c.recovery.feedback
  f.can_keep_observation = f.fresh_return = f.previous_exact = True
  f.returned_can = sign*150
  for i in range(8):
    now = 2.+i*.05
    f.latest, f.checked_at, f.output_time = (now-.01, sign*.10), now, now-.004
    m = lane_model(i, offset=sign*.27, k=sign*.05/16**2, width=3.4)
    c.lane.choose(m, 16., now-.005, now, c.recovery, ready=True, paired=True, blocked=False,
                  previous=sign*.126/16**2, measured=sign*.14/16**2, fallback=0., observed=True)
  assert c.lane.active and sign*c.lane.entry_adjustment > .15
  assert c.lane.goal*sign == pytest.approx(.05+.30*.27, abs=.002)
  assert c.error_filter.update(.10, False) == .10
