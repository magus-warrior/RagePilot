"""Regressions from the Camry's Pop v2 drive. All distances are in metres."""
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from cereal import log, messaging

from openpilot.selfdrive.frogpilot.controls import frogpilot_planner as planner
from openpilot.selfdrive.frogpilot.controls.lib.frogpilot_acceleration import FrogPilotAcceleration
from openpilot.selfdrive.frogpilot.tests.test_camry_freeway_following import freeway_case, Publisher
from openpilot.selfdrive.controls.lib.longitudinal_planner import StandstillRelease
from openpilot.selfdrive.frogpilot.controls.lib.frogpilot_acceleration import get_max_accel_ramp_off
from openpilot.selfdrive.frogpilot.diagnostics import vision_leads
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import strong_step, model
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery, PathRecovery


def test_no_lead_cruise_pulse_and_real_release():
  hold = StandstillRelease()
  def step(i, stop, **options):
    arguments = dict(active=True, valid=True, stamp=1_000_000_000 + i*50_000_000,
                     model_stop=stop, should_stop=stop, cruise=not stop)
    return hold.update(**{**arguments, **options})

  assert not step(0, True)
  assert step(1, False)
  assert step(2, False)
  assert not step(3, True)
  assert step(4, False)
  assert step(5, False)
  assert not step(6, False)
  assert not step(7, False)
  assert not step(8, True)
  assert not step(9, False, active=False)
  assert not step(10, False)


@pytest.mark.parametrize('case', ['invalid', 'repeat', 'gap', 'backwards', 'coast', 'stop'])
def test_standstill_release_requires_distinct_valid_positive_frames(case):
  h = StandstillRelease()
  def pulse(t, **override):
    args = dict(active=True, valid=True, stamp=t*1_000_000, model_stop=False, should_stop=False, cruise=True)
    return h.update(**{**args, **override})
  assert not pulse(100, model_stop=True, should_stop=True)
  assert pulse(150)
  if case == 'stop':
    assert not pulse(200, should_stop=True)
  else:
    assert pulse(dict(gap=350, repeat=150, backwards=130).get(case, 200), valid=case!='invalid', cruise=case!='coast')
  if case == "gap":
    assert pulse(400)
    assert not pulse(450)
    return
  assert pulse(250)
  assert pulse(300)
  assert not pulse(350)


def test_raw_and_fused_leads_can_be_compared():
  lead = NS(x=[95.], y=[-5.6], v=[20.], prob=.51)
  m = NS()
  m.frameId, m.leadsV3, m.velocity = 25,[lead],NS(x=[21.])
  class Inputs(dict):
    logMonoTime={'modelV2':1_000_000_000}
    valid=alive={'modelV2':True}
  sm=Inputs(modelV2=m)
  assert vision_leads(sm,1.02)[0]['relative_speed']==-1.
  assert vision_leads(sm,1.02)[0]['model_ns']==1_000_000_000
  assert vision_leads(sm,1.3) is None


@pytest.mark.parametrize('speed', [10.,15.,20.,25.,30.])
def test_sport_taper_respects_limits_and_final_approach(speed):
  for step in range(-20,151):
    error=step/10
    for limit in (.7,1.,1.7):
      baseline=min(limit,get_max_accel_ramp_off(limit,speed+error,speed))
      later=min(limit,get_max_accel_ramp_off(limit,speed+error,speed,clear_sport=True))
      assert 0. <= baseline <= later <= limit
      if error <= .5: assert later == baseline
  assert get_max_accel_ramp_off(1.3,speed+3,speed,clear_sport=True) > get_max_accel_ramp_off(1.3,speed+3,speed)


@pytest.mark.parametrize('side', [-1,1])
@pytest.mark.parametrize('case', ['clear','blind','late_gap','press','weak','blink','jump','frame_gap','unpaired','limit'])
def test_only_observations_cross_a_clearance_veto(side, case):
  r = ModelPathRecovery()
  for i in range(126):
    gap = i%20 in (6,7) and i<100
    r.feedback.can_keep_observation = not (case=='late_gap' and i==95)
    m = model(offset=.24*side,path_bias=-.20*side)
    if case=='weak' and i==95: m.laneLineProbs[1]=.72
    if case=='jump' and i==95: m=model(offset=-.24*side,path_bias=.2*side)
    limited = gap or (case in ('limit','unpaired') and i>=100)
    result=strong_step(r,m,i+(5 if case=='frame_gap' and i>=95 else 0),limited=limited,
                       matched_output=not (gap or (case=='unpaired' and i>=100)),clearance_allowed=i>=100 and case!='blind',
                       override=case=='press' and i==95,blinker=case=='blink' and i==95)
    if i<110 or case!='clear': assert result==0.
    elif i==110: assert side*result==pytest.approx(.01*PathRecovery.LAT_ACCEL_RATE/15.**2)


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("case", ["eligible", "tight_margin", "inside_line", "weak", "junction", "unpaired", "limited", "signal",
                                  "driver", "late_frame", "inactive", "stronger_turn", "fast", "bad_frame", "skip", "closing"])
def test_outside_bend_needs_both_boundaries_and_full_confirmation(side, case):
  r = ModelPathRecovery()
  k = side * (.003 if case == "stronger_turn" else .002)
  speed = 23. if case == "fast" else 18.
  m = model(offset=.3*side, path_bias=-.22*side, slope=-.02*side if case == "closing" else 0.)
  for line in (*m.laneLines, m.position):
    curve = .0024
    if line is m.laneLines[1]:
      if case == "tight_margin": curve = .00206
      if case == "inside_line": curve = .00198
    line.y = [y + .5*side*curve*x*x for x,y in zip(line.x,line.y)]
  if case == "weak": m.laneLineProbs[1] = .84
  for tick in range(301):
    value = strong_step(r, m, tick + 5*int(case == "skip" and tick >= 95), curvature=k, speed=speed,
                        clearance_allowed=case != "junction", matched_output=case != "unpaired", limited=case == "limited",
                        blinker=case == "signal", override=case == "driver", active=case != "inactive",
                        model_valid=not (case == "bad_frame" and tick == 95), driver_time=None if case == "late_frame" else 10.002+tick*.01)
    delta = side*(value-k)
    if tick < 100 or case not in ("eligible", "tight_margin"):
      assert delta == 0.
      if tick == 135 and case in ("bad_frame", "skip"): break
    else:
      assert 0. < delta <= min(.00006 if case == "tight_margin" else .0004, .06/speed**2) + 1e-12
      if tick == 100: assert delta == pytest.approx(.01*PathRecovery.LAT_ACCEL_RATE/speed**2)
  if case in ("eligible", "tight_margin"):
    assert delta == pytest.approx(.00006 if case == "tight_margin" else .06/speed**2)
    assert r.status["outside_bend_ticks"] == 201
    assert strong_step(r, m, 301, curvature=k, speed=speed, clearance_allowed=False) == k


@pytest.mark.parametrize('case', ['clear', 'lead', 'other_lead', 'pedal', 'experimental', 'standard', 'relaxed', 'sign', 'turn',
                                  'stop', 'negative', 'blinker', 'stale', 'inactive', 'traffic', 'force_decel', 'coast'])
def test_acceleration_taper_only_in_clear_aggressive_cruise(monkeypatch, case):
  p = planner.FrogPilotPlanner.__new__(planner.FrogPilotPlanner)
  p.v_cruise, p.last_update_monotonic = 30., None
  p.cem = NS(experimental_mode=False, stop_light_detected=False)
  p.frogpilot_following = NS(following_lead=False, traffic_mode_blend=0., update=Mock())
  p.frogpilot_acceleration = FrogPilotAcceleration(p)
  p.frogpilot_vcruise = NS(forcing_stop=False, update=Mock(return_value=23.))
  p.starpilot_controls, p.auto_traffic_mode, p.frogpilot_events = Mock(), Mock(), Mock()
  p.update_navigation_trial, p.publish_navigation_status, p.set_lead_status = Mock(), Mock(), Mock(return_value=False)
  monkeypatch.setattr(planner, 'response_enabled', lambda toggles: True)
  flags = NS(acceleration_profile=2, deceleration_profile=0, map_acceleration=False, map_deceleration=False,
             human_acceleration=True, ragepilot_responsive_takeoff=True, adjacent_paths=False, adjacent_path_metrics=False,
             blind_spot_path=False, lane_detection=False, pause_lateral_below_speed=0., pause_lateral_below_signal=False)
  car = NS(vEgo=20., aEgo=0., leftBlinker=case=='blinker', rightBlinker=False, standstill=False, canValid=True,
           gearShifter='drive', gasPressed=case=='pedal', brakePressed=False, brakeHoldActive=False, parkingBrake=False)
  fp_car = NS(ecoGear=False, sportGear=False, forceCoast=case=='coast', trafficMode=case=='traffic')
  m = NS(position=NS(x=[150.]), orientationRate=NS(z=[0.]), velocity=NS(x=[20.]),
         meta=NS(laneChangeState='preLaneChange' if case=='turn' else 'off'),
         action=NS(longitudinalValid=True, shouldStop=case=='stop', desiredAcceleration=-.05 if case=='negative' else .1))
  radar = NS(leadOne=NS(status=case=='lead', dRel=40., vLead=20.), leadTwo=NS(status=case=='other_lead'))
  ctl = NS(enabled=True, vCruise=108. if case=='sign' else 82.8, experimentalMode=case=='experimental',
           forceDecel=case=='force_decel', personality=getattr(log.LongitudinalPersonality, case if case in ('standard','relaxed') else 'aggressive'))
  p.update(car, ctl, fp_car, None, NS(status=None, gpsOK=False), m, False, radar, flags,
           carControl=NS(longActive=case!='inactive'), cruise_inputs_valid=case!='stale')
  expected = .75 + (.35 * 2.5 / 8. if case == 'clear' else 0.)
  assert p.frogpilot_acceleration.max_accel == pytest.approx(expected)


@pytest.mark.parametrize('case', ['pulse', 'release', 'pedal', 'moving', 'lead', 'disabled', 'not_model_stop'])
def test_standstill_release_at_publication(tmp_path, monkeypatch, case):
  from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
  p, sm, toggles = freeway_case(tmp_path)
  toggles.conditional_experimental_mode = case != 'disabled'
  toggles.ragepilot_modern_longitudinal = False
  cs, controls = sm['carState'], sm['controlsState']
  cs.vEgo, cs.standstill = 0., True
  sm['radarState'].leadOne.status = False
  controls.enabled = True
  p.update(False, sm, toggles)
  p.allow_throttle = True
  pm = Publisher()
  original = messaging.new_message
  def stamp_message(service):
    msg = original(service)
    msg.logMonoTime = sm.logMonoTime['modelV2'] + 5_000_000
    return msg
  monkeypatch.setattr(lp.messaging, 'new_message', stamp_message)
  for i in range(5):
    sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000 + 50_000_000*i)
    stop = i == 0 or (case == 'pulse' and i >= 3)
    controls.experimentalMode = stop and case != 'not_model_stop'
    cs.gasPressed = i > 0 and case == 'pedal'
    if i > 0 and case == 'moving': cs.standstill = False
    if i > 0 and case == 'lead': p.lead_one.status = True
    sm['modelV2'].action.shouldStop = stop
    sm['modelV2'].action.desiredAcceleration = -.3 if stop else .68
    monkeypatch.setattr(lp, 'get_accel_from_plan', lambda *args, **kwargs: (-.3, True) if stop else (.68, False))
    p.publish(False, False, sm, pm, toggles)
    plan = pm.message.longitudinalPlan
    held = case in ('pulse', 'release') and i in (1, 2)
    assert pm.message.valid
    assert plan.shouldStop == (stop or held)
    if held:
      assert plan.aTarget == 0. and not plan.allowThrottle
    elif not stop:
      assert plan.aTarget == pytest.approx(.68) and plan.allowThrottle
