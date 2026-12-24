from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as source
from openpilot.selfdrive.frogpilot.controls.lib.longitudinal_features import TrafficLeadDeparture
from openpilot.selfdrive.frogpilot.tests.test_starpilot_planner import Publisher, planner_setup


@pytest.fixture
def traffic_stop(tmp_path, monkeypatch):
  fixture, sm, toggles = planner_setup(tmp_path)
  planner = source.LongitudinalPlanner(fixture.core.CP.original)
  toggles.ragepilot_improved_stop_and_go = True
  toggles.ragepilot_responsive_takeoff = True
  toggles.vEgoStopping = .25
  start = 1_000_000_000
  now = [start]
  new_message = source.messaging.new_message

  def timed_message(service):
    msg = new_message(service)
    msg.logMonoTime = now[0]
    return msg

  monkeypatch.setattr(source.messaging, 'new_message', timed_message)
  monkeypatch.setattr(source, 'time', SimpleNamespace(monotonic_ns=lambda: now[0]))
  cs, cc, plan = sm['carState'], sm['carControl'], sm['frogpilotPlan']
  cs.vEgo, cs.standstill, cs.canValid, cs.gearShifter = 0., True, True, 'drive'
  cc.longActive = True
  sm['controlsState'].experimentalMode = True
  sm['controlsState'].longControlState = 'stopping'
  sm['frogpilotCarState'].trafficMode = True
  plan.trafficModeBlend, plan.tFollow = 1., .5
  model = sm['modelV2']
  model.position.x = model.velocity.x = [0.] * 33
  model.action.desiredAcceleration, model.action.shouldStop = .05, True
  radar = sm['radarState']
  lead = radar.leadOne
  lead.status = lead.radar = True
  lead.radarTrackId = 42
  lead.dRel, lead.vLead, lead.aLeadK, lead.aLeadTau, lead.modelProb = 5.1, .4, .25, 1.5, 1.
  publisher = Publisher()

  def step(frame, *, stale=False):
    now[0] = start + frame * 50_000_000
    sm.logMonoTime = dict.fromkeys(sm, now[0])
    sm.logMonoTime['radarState'] = now[0] - (250_000_000 if stale else 0)
    planner.update(False, sm, toggles)
    planner.publish(False, False, sm, publisher, toggles)
    return publisher.message.longitudinalPlan

  return sm, step


def test_frogpilot_traffic_release_and_low_speed_handoff(traffic_stop):
  sm, step = traffic_stop
  for frame in range(6):
    assert step(frame).shouldStop
  plan = step(6)
  assert plan.hasLead and not plan.shouldStop
  assert plan.aTarget == pytest.approx(.5)

  cs = sm['carState']
  cs.vEgo, cs.standstill = .6, False
  sm['radarState'].leadOne.vLead = 1.0
  assert step(7).aTarget == pytest.approx(.5 * (.6 / .95))
  cs.vEgo = 1.2
  assert step(8).aTarget < .31


@pytest.mark.parametrize('velocity,decel', [(.55, -.11), (.275, -.05)])
@pytest.mark.parametrize('profile', ['aggressive', 'standard', 'relaxed'])
def test_slowing_lead_while_model_and_plan_still_stop(traffic_stop, velocity, decel, profile):
  sm, step = traffic_stop
  sm['controlsState'].personality = profile
  lead = sm['radarState'].leadOne
  lead.dRel, lead.vLead, lead.aLeadK = 7.14, velocity, decel
  for frame in range(6):
    assert step(frame).shouldStop
  for frame in range(6, 10):
    plan = step(frame)
    if profile == 'aggressive':
      assert plan.shouldStop and plan.aTarget < .15
    else:
      assert not plan.shouldStop and plan.aTarget == pytest.approx(.5)
  # The same track accelerates away. No extra confirmation delay.
  lead.dRel, lead.vLead, lead.aLeadK = 7.23, .65, .4
  plan = step(10)
  assert not plan.shouldStop and plan.aTarget == pytest.approx(.5)


def test_slowing_lead_cannot_pass_confirmation_to_a_replacement(traffic_stop):
  sm, step = traffic_stop
  sm['controlsState'].personality = 'aggressive'
  lead = sm['radarState'].leadOne
  lead.vLead, lead.aLeadK = .4, -.05
  for frame in range(8):
    assert step(frame).shouldStop
  lead.radarTrackId, lead.aLeadK = 43, .25
  for frame in range(8, 14):
    assert step(frame).shouldStop
  assert not step(14).shouldStop


def test_deceleration_check_only_applies_before_first_release(traffic_stop):
  sm, step = traffic_stop
  sm['controlsState'].personality = 'aggressive'
  for frame in range(7):
    plan = step(frame)
  assert not plan.shouldStop
  sm['radarState'].leadOne.aLeadK = -.05
  assert not step(7).shouldStop
  sm['radarState'].leadOne.vLead = .1
  assert step(8).shouldStop


def test_traffic_departure_uses_the_confirmed_radar_lead(traffic_stop):
  sm, step = traffic_stop
  radar = sm['radarState']
  radar.leadTwo = radar.leadOne
  radar.leadOne.modelProb = 0.
  radar.leadOne.radarTrackId = 84
  for frame in range(7):
    plan = step(frame)
  assert not plan.shouldStop and plan.longitudinalPlanSource == 'lead1'


@pytest.mark.parametrize('interruption', [
  'brake', 'gas', 'hold', 'park', 'disengage', 'traffic_exit', 'forced_stop', 'red_light', 'stop_sign', 'map_stop',
  'force_decel', 'model_brake', 'stale_radar', 'lead_braking', 'lead_stopped', 'lead_unmatched', 'conflicting_lead',
])
def test_frogpilot_traffic_creep_releases_authority_on_interruption(traffic_stop, interruption):
  sm, step = traffic_stop
  for frame in range(7):
    plan = step(frame)
  assert plan.aTarget == pytest.approx(.5)

  cs, fp, radar = sm['carState'], sm['frogpilotPlan'], sm['radarState']
  if interruption in ('brake', 'gas', 'hold'):
    setattr(cs, {'brake': 'brakePressed', 'gas': 'gasPressed', 'hold': 'brakeHoldActive'}[interruption], True)
  elif interruption == 'park':
    cs.gearShifter = 'park'
  elif interruption == 'disengage':
    sm['carControl'].longActive = False
  elif interruption == 'traffic_exit':
    sm['frogpilotCarState'].trafficMode = False
  elif interruption in ('forced_stop', 'red_light', 'stop_sign', 'map_stop'):
    setattr(fp, {'forced_stop': 'forcingStop', 'red_light': 'redLight', 'stop_sign': 'stopSignConfirmed',
                'map_stop': 'mapStopActive'}[interruption], True)
  elif interruption == 'force_decel':
    sm['controlsState'].forceDecel = True
  elif interruption == 'model_brake':
    sm['modelV2'].action.desiredAcceleration = -.4
  elif interruption == 'lead_braking':
    radar.leadOne.aLeadK = -.3
  elif interruption == 'lead_stopped':
    radar.leadOne.vLead = 0.
  elif interruption == 'lead_unmatched':
    radar.leadOne.modelProb = 0.
  elif interruption == 'conflicting_lead':
    radar.leadTwo.status = radar.leadTwo.radar = True
    radar.leadTwo.dRel, radar.leadTwo.vLead = 4.9, 0.
  plan = step(7, stale=interruption == 'stale_radar')
  assert plan.shouldStop and plan.aTarget < .15


def test_departure_confirmation_uses_distinct_frames_of_the_same_radar_track():
  creep = TrafficLeadDeparture()
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=3, modelProb=1., dRel=5., yRel=.1, vLead=.6, aLeadK=.1)
  start = 1_000_000_000

  def step(t):
    return creep.update(allowed=True, standstill=True, speed=0., leads=[lead], radar_time=t)

  for _ in range(10):
    assert step(start) is None
  assert step(start + 150_000_000) is None
  lead.radarTrackId = 4
  assert step(start + 300_000_000) is None
  assert step(start + 450_000_000) is None
  assert step(start + 600_000_000) == pytest.approx(.5)
  for t in range(start + 650_000_000, start + 3_600_000_000, 50_000_000):
    assert step(t) == pytest.approx(.5)
  assert step(start + 3_600_000_000) is None


@pytest.mark.parametrize('duplicate,expected', [(True, .5), (False, None)])
def test_departure_retains_confirmation_across_coincident_radar_tracks(duplicate, expected):
  creep = TrafficLeadDeparture()
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=2, modelProb=1., dRel=5., yRel=.1, vLead=.6, aLeadK=.1)
  second = SimpleNamespace(**(vars(lead) | {'radarTrackId': 1613, 'dRel': 5.15 if duplicate else 6., 'modelProb': 0.}))

  def step(t, leads):
    return creep.update(allowed=True, standstill=True, speed=0., leads=leads, radar_time=t)

  start = 1_000_000_000
  assert step(start, [lead]) is None
  assert step(start + 100_000_000, [lead, second]) is None
  second.modelProb = 1.0
  assert step(start + 200_000_000, [second]) is None
  assert step(start + 300_000_000, [second]) == expected


def prepare_handoff(traffic_stop):
  sm, step = traffic_stop
  for frame in range(8):
    plan = step(frame)
  assert not plan.shouldStop and plan.aTarget == pytest.approx(.5)
  cs, cc, controls = sm['carState'], sm['carControl'], sm['controlsState']
  cs.standstill, cs.vEgo, cs.aEgo = False, .195, 1.22
  cc.actuators.accel = .5
  controls.longControlState, controls.experimentalMode = 'pid', False
  model = sm['modelV2']
  model.action.shouldStop, model.action.desiredAcceleration = False, .064
  lead = sm['radarState'].leadOne
  lead.dRel, lead.vLead, lead.aLeadK = 6.83, 1.49, .88
  return sm, step


@pytest.mark.parametrize('measured,requested,expected', [(1.22, .5, .5), (.25, .5, .25), (.8, .3, .3), (1., 1., .5)])
def test_departure_reconciles_only_a_moving_vehicle_once(traffic_stop, measured, requested, expected):
  sm, step = prepare_handoff(traffic_stop)
  sm['carState'].aEgo, sm['carControl'].actuators.accel = measured, requested
  plan = step(8)
  assert plan.accels[0] == pytest.approx(expected, abs=.001)
  assert not plan.shouldStop and plan.aTarget <= sm['frogpilotPlan'].maxAcceleration
  sm['carState'].aEgo = .01
  sm['carControl'].actuators.accel = .01
  # A second solve uses its own trajectory. There is no continuing launch floor.
  from openpilot.selfdrive.controls.lib.longitudinal_planner import CONTROL_N_T_IDX
  import numpy as np
  assert step(9).accels[0] == pytest.approx(np.interp(.05, CONTROL_N_T_IDX, plan.accels), abs=.001)


@pytest.mark.parametrize('reason', [
  'stopped', 'no_motion', 'no_command', 'new_track', 'closing', 'braking_lead', 'short_gap', 'cut_in',
  'gas', 'brake', 'hold', 'park', 'inactive', 'experimental', 'forced_stop', 'red_light', 'model_stop',
  'stale_radar', 'traffic_exit', 'no_throttle', 'steering_signal',
])
def test_no_handoff_when_interrupted(traffic_stop, reason):
  sm, step = prepare_handoff(traffic_stop)
  cs, cc, fp = sm['carState'], sm['carControl'], sm['frogpilotPlan']
  radar, model = sm['radarState'], sm['modelV2']
  lead = radar.leadOne
  if reason == 'stopped':
    cs.standstill, cs.vEgo = True, 0.
  elif reason == 'no_motion':
    cs.aEgo = 0.
  elif reason == 'no_command':
    cc.actuators.accel = 0.
  elif reason == 'new_track':
    lead.radarTrackId = 7
  elif reason == 'closing':
    lead.vLead = .1
  elif reason == 'braking_lead':
    lead.aLeadK = -.1
  elif reason == 'short_gap':
    lead.dRel = 6.05
  elif reason == 'cut_in':
    radar.leadTwo = lead
    radar.leadTwo.dRel = 4.8
    radar.leadTwo.radarTrackId = 777
  elif reason in ('gas', 'brake', 'hold', 'steering_signal'):
    setattr(cs, {'gas':'gasPressed', 'brake':'brakePressed', 'hold':'brakeHoldActive', 'steering_signal':'leftBlinker'}[reason], True)
  elif reason == 'park':
    cs.gearShifter = 'park'
  elif reason == 'inactive':
    cc.longActive = False
  elif reason == 'experimental':
    sm['controlsState'].experimentalMode = True
  elif reason == 'forced_stop':
    fp.forcingStop = True
  elif reason == 'red_light':
    fp.redLight = True
  elif reason == 'model_stop':
    model.action.shouldStop = True
  elif reason == 'traffic_exit':
    sm['frogpilotCarState'].trafficMode = False
  elif reason == 'no_throttle':
    model.action.desiredAcceleration = -.1
  plan = step(8, stale=reason == 'stale_radar')
  assert plan.accels[0] < .1


def test_model_clears_two_frames_after_wheel_motion(traffic_stop):
  sm, step = prepare_handoff(traffic_stop)
  model, cs = sm['modelV2'], sm['carState']
  model.action.shouldStop = True
  for i, (v, a) in enumerate([(.067, .00008), (.214, .008)]):
    cs.vEgo, model.action.desiredAcceleration = v, a
    p = step(8+i)
    assert p.accels[0] < .3 and p.aTarget == pytest.approx(.5)
  cs.vEgo = .312
  model.action.shouldStop, model.action.desiredAcceleration = False, .023
  p = step(10)
  assert p.accels[0] == pytest.approx(.5, abs=.001)
  assert not p.shouldStop
  from openpilot.selfdrive.controls.lib.longitudinal_planner import CONTROL_N_T_IDX
  import numpy as np
  assert step(11).accels[0] == pytest.approx(np.interp(.05, CONTROL_N_T_IDX, p.accels), abs=.001)


@pytest.mark.parametrize('cause', ['expired', 'brake', 'gas', 'intervening_stop', 'negative', 'cut_in', 'stale', 'inactive'])
def test_deferred_handoff_is_cancelled_on_interruption(traffic_stop, cause):
  sm, step = prepare_handoff(traffic_stop)
  model, cs, fp = sm['modelV2'], sm['carState'], sm['frogpilotPlan']
  model.action.shouldStop = True
  assert step(8).accels[0] < .1
  if cause == 'brake': cs.brakePressed = True
  if cause == 'gas': cs.gasPressed = True
  if cause == 'intervening_stop': fp.forcingStop = True
  if cause == 'negative': model.action.desiredAcceleration = -.01
  if cause == 'inactive': sm['carControl'].longActive = False
  if cause == 'cut_in':
    sm['radarState'].leadTwo = sm['radarState'].leadOne
    sm['radarState'].leadTwo.dRel = 4.8
  step(9, stale=cause == 'stale')
  cs.brakePressed = cs.gasPressed = fp.forcingStop = sm['radarState'].leadTwo.status = False
  sm['carControl'].longActive = True
  if cause == 'expired':
    step(10)
    step(11)
  model.action.shouldStop, model.action.desiredAcceleration = False, .05
  assert step(12 if cause == 'expired' else 10).accels[0] < .45


def test_reappearing_stop_discards_handoff(traffic_stop):
  sm, step = prepare_handoff(traffic_stop)
  model, cs = sm['modelV2'], sm['carState']
  cs.standstill, cs.vEgo = True, 0.
  assert step(8).aTarget == pytest.approx(.5)
  cs.standstill, cs.vEgo = False, .19
  model.action.shouldStop = True
  assert step(9).accels[0] < .3
  model.action.shouldStop = False
  assert step(10).accels[0] < .35


def test_waiting_pair_continues_one_confirmed_traffic_departure(traffic_stop):
  sm, step = traffic_stop
  radar = sm['radarState']
  first = radar.leadOne
  first.vLead = .20
  radar.leadTwo = first
  radar.leadTwo.radarTrackId, radar.leadTwo.modelProb = 84, 0.
  for frame in range(2):
    assert step(frame).shouldStop
  for frame in range(2, 9):
    first.vLead = .25 + (frame - 2) * .025
    radar.leadTwo = first
    plan = step(frame)
    assert plan.shouldStop == (frame < 8)
  assert plan.aTarget == pytest.approx(.5)
  sm['modelV2'].action.shouldStop = False
  first.radarTrackId, first.dRel, first.vLead = 84, 5.12, .425
  radar.leadTwo = first
  plan = step(9)
  assert not plan.shouldStop and plan.aTarget == pytest.approx(.5)


@pytest.mark.parametrize('case', [
  'normal', 'one_pair', 'far_pair', 'weak_pair', 'unknown_id', 'early', 'expired', 'gap', 'lateral', 'slowing',
  'stopped', 'braking', 'weak', 'stale', 'repeated', 'veto', 'model_stop', 'moving', 'prior_jump', 'first_jump', 'conflict',
])
def test_waiting_track_switch_requires_continuous_departure(case):
  creep = TrafficLeadDeparture()
  first = SimpleNamespace(status=True, radar=True, radarTrackId=42, modelProb=1., dRel=5., yRel=.1, vLead=.20, aLeadK=.2)
  alt = SimpleNamespace(**(vars(first) | {'radarTrackId': 84, 'modelProb': 0.}))

  def tick(frame, leads, **kw):
    return creep.update(radar_time=1_000_000_000 + int(frame*50_000_000), speed=0., leads=leads,
                        **(dict(allowed=True, standstill=True, model_departing=True) | kw))

  if case == 'far_pair':
    alt.dRel = 6.
  if case == 'weak_pair':
    first.modelProb = .8
  if case != 'one_pair':
    assert tick(0, [first, alt]) is None
  assert tick(1, [first, alt]) is None
  first.modelProb, first.vLead = 1., .30
  switch = {'expired': 13, 'early': 8}.get(case, 9)
  for frame in range(2, switch):
    first.dRel = 5. + int((case == 'first_jump' and frame == 2) or (case == 'prior_jump' and frame == 5))
    assert tick(frame, [first, first]) == (.5 if frame >= 8 else None)

  alt.modelProb, alt.vLead, alt.dRel = 1., .325, 5.02
  changes = {'unknown_id': ('radarTrackId', 101), 'weak': ('modelProb', .9), 'gap': ('dRel', 5.5),
             'lateral': ('yRel', .6), 'slowing': ('vLead', .26), 'braking': ('aLeadK', -.1), 'stopped': ('vLead', 0.)}
  if case in changes:
    setattr(alt, *changes[case])
  switch += {'repeated': -1, 'stale': 2}.get(case, 0)
  if case == 'conflict':
    first.vLead = 0.
  result = tick(switch, [alt, first if case == 'conflict' else alt], allowed=case != 'veto',
                standstill=case != 'moving', model_departing=case != 'model_stop')
  assert result == (.5 if case == 'normal' else None)
  if case == 'normal':
    assert tick(68, [alt]) is None


@pytest.mark.parametrize('case', ['slower', 'closing', 'model_stop', 'braking', 'repeated', 'new_track'])
def test_switched_track_must_continue_opening_until_confirmed(case):
  creep = TrafficLeadDeparture()
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=5, modelProb=1., dRel=5., yRel=0., vLead=.2, aLeadK=.25)
  other = SimpleNamespace(**(vars(lead) | {'radarTrackId': 6}))

  def step(frame, leads, releasing=True):
    return creep.update(allowed=True, standstill=True, speed=0., leads=leads,
                        radar_time=1_000_000_000 + frame*50_000_000, model_departing=releasing)

  for i in range(2):
    assert step(i, [lead, other]) is None
  lead.vLead = .3
  for i in range(2, 9):
    assert step(i, [lead]) == (.5 if i == 8 else None)
  other.vLead = .4
  assert step(9, [other]) == .5
  if case == 'slower':
    other.vLead = .35
  elif case == 'closing':
    other.dRel -= .05
  elif case == 'braking':
    other.aLeadK = -.05
  elif case == 'new_track':
    other.radarTrackId = 7
  assert step(9 if case == 'repeated' else 10, [other], case != 'model_stop') is None
  assert not creep.confirmed


def test_departure_compares_motion_per_track_when_vision_match_moves_back():
  creep = TrafficLeadDeparture()
  first = SimpleNamespace(status=True, radar=True, radarTrackId=1, modelProb=1., dRel=5., yRel=0., vLead=.2, aLeadK=.2)
  second = SimpleNamespace(**(vars(first) | {'radarTrackId': 2}))

  def step(i, leads):
    return creep.update(allowed=True, standstill=True, speed=0., leads=leads, radar_time=1_000_000_000 + i*50_000_000,
                        model_departing=True)

  assert step(0, [first, second]) is None
  assert step(1, [first, second]) is None
  first.vLead = .3
  for i in range(2, 9):
    assert step(i, [first]) == (.5 if i == 8 else None)
  second.vLead = .4
  assert step(9, [second]) == .5
  first.vLead, first.dRel, second.modelProb, second.vLead = .55, 5.1, 0., .45
  assert step(10, [second, first]) == .5
  first.vLead, second.modelProb, second.vLead = .60, 1., .50
  assert step(11, [second, first]) == .5
  first.vLead = .58
  assert step(12, [first, second]) is None


def launch_case(traffic_stop):
  sm, step = traffic_stop
  controls, model = sm['controlsState'], sm['modelV2']
  controls.enabled, controls.experimentalMode, controls.personality = True, False, 'aggressive'
  model.action.desiredAcceleration, model.action.shouldStop = .16, False
  sm['frogpilotPlan'].accelerationJerk = 100./6.
  sm['frogpilotPlan'].speedJerk = 2.5/6.
  lead = sm['radarState'].leadOne

  def advance(i):
    lead.dRel, lead.vLead, lead.aLeadK = 4.2+.03*i+.001*i*i, .4+.06*i, .9
    lead.vRel = lead.vLead
    if i == 8:
      controls.longControlState = 'pid'
    return step(i)

  return sm, advance


@pytest.mark.parametrize('case', ['ordinary', 'standard', 'relaxed', 'coast', 'gas', 'brake', 'model_stop', 'force', 'other',
                                  'stop', 'turn', 'steer', 'experimental', 'standing', 'blinker', 'disengage', 'lane_change'])
def test_confirmed_launch_only_on_clear_stationary_departure(traffic_stop, case):
  sm, advance = launch_case(traffic_stop)
  controls, cs, model = sm['controlsState'], sm['carState'], sm['modelV2']
  values = [advance(i).aTarget for i in range(13)]
  assert max(values[:6]) <= .5 and values[7] == pytest.approx(.5)
  assert .5 < values[-1] <= 1.25
  if case in ('standard', 'relaxed'): controls.personality = case
  if case == 'gas': cs.gasPressed = True
  if case == 'brake': cs.brakePressed = True
  if case == 'coast': sm['frogpilotCarState'].forceCoast = True
  if case == 'model_stop': model.action.shouldStop = True
  if case == 'force': controls.forceDecel = True
  if case == 'stop': sm['frogpilotPlan'].redLight = True
  if case == 'turn': model.action.desiredCurvature = -.01
  if case == 'steer': cs.steeringPressed = True
  if case == 'experimental': controls.experimentalMode = True
  if case == 'standing': cs.standstill = False
  if case == 'blinker': cs.rightBlinker = True
  if case == 'disengage': controls.enabled = False
  if case == 'lane_change': model.meta.laneChangeState = 'laneChangeStarting'
  if case == 'other':
    radar = sm['radarState']
    radar.leadTwo = radar.leadOne
    radar.leadTwo.vLead = radar.leadTwo.vRel = 0.
  a = advance(13).aTarget
  if case == 'ordinary':
    assert values[-1] <= a <= values[-1]+.07501 and a <= .70001
  else:
    assert a <= .50001


@pytest.mark.parametrize('case', ['stale', 'same_sample', 'falling', 'slower', 'braking', 'bad_velocity', 'new_id',
                                  'disabled', 'negative_plan', 'unconfirmed', 'timeout', 'normal'])
def test_confirmed_launch_requires_continuing_motion_and_positive_plan(case):
  departure = TrafficLeadDeparture()
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=4, modelProb=1., dRel=4.5, yRel=0.,
                         vLead=1., vRel=1., aLeadK=.8)
  t = 1_000_000_000
  for i in range(11):
    lead.vLead = lead.vRel = 1.+i*.05
    lead.dRel = 4.5+i*.06
    stamp = t+i*50_000_000
    departure.update(allowed=True, standstill=True, speed=0., leads=[lead], radar_time=stamp)
    target = departure.confirmed_launch(True, [lead], .42)
    if i < 7:
      assert target is None
  assert target == pytest.approx(.70)
  if case == 'falling': lead.dRel -= .1
  if case == 'slower': lead.vLead = lead.vRel = 1.3
  if case == 'braking': lead.aLeadK = -.2
  if case == 'bad_velocity': lead.vRel = float('nan')
  if case == 'new_id': lead.radarTrackId = 75
  if case == 'unconfirmed': departure.reset()
  stamp += {'stale': 150_000_000, 'same_sample': 0, 'timeout': 2_000_000_000}.get(case, 50_000_000)
  departure.update(allowed=True, standstill=True, speed=0., leads=[lead], radar_time=stamp)
  target = departure.confirmed_launch(case != 'disabled', [lead], -.1 if case == 'negative_plan' else .42)
  if case == 'normal':
    assert target == pytest.approx(.70)
  else:
    assert target is None


@pytest.mark.parametrize('case', ['valid', 'change', 'repeated', 'unmatched', 'slowing', 'stationary', 'short',
                                  'cut_in', 'mixed', 'weak', 'signal', 'model_stop', 'stale', 'gas', 'brake',
                                  'standard', 'relaxed', 'red', 'partial', 'slow', 'close_fast'])
def test_confirmed_launch_crawl_coast_needs_two_fresh_rising_radar_updates(tmp_path, case):
  from openpilot.selfdrive.frogpilot.tests.test_camry_traffic_pickup import traffic_inputs

  p, sm, _ = traffic_inputs(tmp_path, speed=3.8, gap=14.7, relative=-.1, accel=-.4)
  sm['frogpilotPlan'].tFollow = .77
  sm['modelV2'].action.desiredAcceleration = -.25
  a, b = sm['radarState'].leadOne, sm['radarState'].leadTwo
  a.aLeadK = b.aLeadK = 1.
  sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000)
  p._traffic_response(sm, 3.8, 22., 1_005_000_000)
  assert not p.crawl_coast
  sm.logMonoTime = dict.fromkeys(sm, 1_050_000_000)
  for lead in (a, b):
    lead.vLead = lead.vLeadK = 3.75
    lead.vRel = -.05
  if case == 'change': a.radarTrackId = 78
  if case == 'repeated': sm.logMonoTime['radarState'] = 1_000_000_000
  if case == 'unmatched': a.radar = False
  if case == 'slowing': b.aLeadK = -.2
  if case == 'stationary': a.vLead = 0.
  if case == 'short': a.dRel = b.dRel = 10.
  if case == 'cut_in': b.dRel -= 2.
  if case == 'mixed': b.modelProb = 0.
  if case == 'weak': a.modelProb = .8
  if case == 'signal': sm['carState'].leftBlinker = True
  if case == 'model_stop': sm['modelV2'].action.shouldStop = True
  if case == 'stale': sm.logMonoTime['modelV2'] -= 150_000_000
  if case == 'gas': sm['carState'].gasPressed = True
  if case == 'brake': sm['carState'].brakePressed = True
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'red': sm['frogpilotPlan'].redLight = True
  if case == 'partial': sm['frogpilotPlan'].trafficModeBlend = .9
  if case == 'slow': a.vLead = 3.66
  if case == 'close_fast': a.vLead, a.vRel = 2.7, -1.1
  p._traffic_response(sm, 3.8, 22., 1_055_000_000)
  assert p.crawl_coast == (1. if case == 'valid' else 0.)


@pytest.mark.parametrize('gap', [4.5, 4.92, 5.47, 6.25])
def test_confirmed_launch_holds_when_lead_stops_again_before_wheel_motion(traffic_stop, gap):
  sm, advance = launch_case(traffic_stop)
  _, step = traffic_stop
  for i in range(15):
    plan = advance(i)
  assert plan.aTarget > .5 and not plan.shouldStop
  lead = sm['radarState'].leadOne
  lead.vLeadK = lead.vLead = lead.vRel = 0.
  lead.aLeadK, lead.dRel = -3., gap
  sm['modelV2'].action.shouldStop = True
  sm['modelV2'].action.desiredAcceleration = -1.
  for frame in range(15, 24):
    plan = step(frame)
    assert plan.shouldStop and plan.aTarget <= 0. and not plan.allowThrottle
  sm['modelV2'].action.shouldStop = False
  sm['modelV2'].action.desiredAcceleration = .2
  lead.vLeadK = lead.vLead = lead.vRel = 1.
  lead.aLeadK = .8
  for frame in range(24, 32):
    lead.dRel += .05
    plan = step(frame)
  assert not plan.shouldStop and plan.aTarget >= .5 and plan.allowThrottle


@pytest.mark.parametrize('case', ['duplicate', 'slower', 'unmatched', 'closer', 'no_vision', 'braking', 'bad_speed'])
def test_crawl_departure_checks_both_returns_before_easing_brakes(case):
  from openpilot.selfdrive.controls.lib.longitudinal_planner import crawl_departure_weight

  a = SimpleNamespace(status=True, radar=True, radarTrackId=826, modelProb=.99, dRel=6.72, yRel=.05,
                      vLead=1.52, vRel=.92, aLeadK=.35)
  b = SimpleNamespace(**vars(a))
  b.radarTrackId, b.modelProb = 608, 0.
  if case == 'slower': b.vLead = .4
  if case == 'unmatched': b.yRel = 1.3
  if case == 'closer': b.dRel = 6.2
  if case == 'no_vision': a.modelProb = .85
  if case == 'braking': b.aLeadK = -.05
  if case == 'bad_speed': b.vRel = float('nan')
  for leads in ((a, b), (b, a)):
    weight = crawl_departure_weight(leads, .6, .51, -.6, .5, -.25)
    assert (weight > 0.) == (case == 'duplicate')
    assert not crawl_departure_weight(leads, 0., .51, -.6, .5, -.25)
    assert not crawl_departure_weight(leads, .6, .51, -.6, -.2, -.25)


def test_rising_departure_remains_within_existing_planner_margin():
  departure = TrafficLeadDeparture()
  lead = SimpleNamespace(status=True, radar=True, radarTrackId=4, modelProb=.99, dRel=5., yRel=0.,
                         vLead=1.1, vRel=1.1, aLeadK=1.)
  for i in range(9):
    lead.dRel, lead.vLead, lead.vRel = 5.+i*.08, 1.1+i*.05, 1.1+i*.05
    departure.update(allowed=True, standstill=True, speed=0., leads=[lead], radar_time=1_000_000_000+i*50_000_000)
    target = departure.confirmed_launch(True, [lead], .25+.03*i)
    if i < 7:
      assert target is None
    else:
      assert target == pytest.approx(.5+(i-6)*.10)
      assert target <= .700001
