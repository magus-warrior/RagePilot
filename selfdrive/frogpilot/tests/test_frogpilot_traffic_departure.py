from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as source
from openpilot.selfdrive.frogpilot.controls.lib.longitudinal_features import TrafficLeadDeparture
from openpilot.selfdrive.frogpilot.tests.test_starpilot_planner import Publisher, planner_setup


@pytest.fixture
def traffic_stop(tmp_path, monkeypatch):
  fixture, sm, toggles = planner_setup(tmp_path)
  planner = source.LongitudinalPlanner(fixture.core.CP.original)
  toggles.toadpilot_improved_stop_and_go = True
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
