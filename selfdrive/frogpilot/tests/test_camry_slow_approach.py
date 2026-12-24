"""Camry radar approaches, including a lead braking to standstill."""
import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.frogpilot.tests.test_camry_traffic_pickup import plan, traffic_inputs
from openpilot.selfdrive.frogpilot.tests.test_starpilot_planner import Publisher


def approach(tmp_path, crawl):
  if crawl:
    p, sm, flags = traffic_inputs(tmp_path, speed=1.5, gap=8., relative=-1.5, accel=-.75)
    sm['frogpilotPlan'].tFollow = .53
  else:
    p, sm, flags = traffic_inputs(tmp_path, speed=13., gap=16., relative=-.7, accel=-.42)
    sm['frogpilotCarState'].trafficMode = False
    sm['frogpilotPlan'].trafficModeBlend = 0.
    sm['modelV2'].action.desiredAcceleration = -.85
    sm['radarState'].leadOne.aLeadK = sm['radarState'].leadTwo.aLeadK = -.65
  return p, sm, flags


@pytest.mark.parametrize('crawl', [True, False])
@pytest.mark.parametrize('case', ['confirmed', 'stale', 'repeat', 'switch', 'jump', 'single', 'vision', 'weak', 'invalid', 'standard',
                                  'relaxed', 'stop', 'brake', 'gas', 'steering', 'signal', 'turn', 'red', 'forced', 'off', 'standstill',
                                  'disagree', 'radar_error', 'rapid', 'nan', 'opening', 'experimental'])
def test_two_fresh_observations(tmp_path, monkeypatch, crawl, case):
  p, sm, flags = approach(tmp_path, crawl)
  radar, cs, fp = sm['radarState'], sm['carState'], sm['frogpilotPlan']
  leads = radar.leadOne, radar.leadTwo
  for i in range(2):
    radar.mdMonoTime = 950_000_000 + i*50_000_000
    if i:
      if case == 'stale': radar.mdMonoTime -= 200_000_000
      if case == 'repeat': radar.mdMonoTime -= 50_000_000
      if case == 'switch':
        for lead in leads: lead.radarTrackId += 1
      if case == 'jump':
        for lead in leads: lead.dRel -= 1.
      if case == 'single': leads[1].status = False
      if case == 'vision': leads[1].radar = False
      if case == 'weak': leads[0].modelProb = leads[1].modelProb = .8
      if case == 'invalid': sm.valid = {**sm.valid, 'radarState': False}
      if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
      if case == 'stop': sm['modelV2'].action.shouldStop = True
      if case == 'brake': cs.brakePressed = True
      if case == 'gas': cs.gasPressed = True
      if case == 'steering': cs.steeringPressed = True
      if case == 'signal': cs.rightBlinker = True
      if case == 'turn': sm['modelV2'].action.desiredCurvature = .2
      if case == 'red': fp.redLight = True
      if case == 'forced': fp.forcingStop = True
      if case == 'off': sm['carControl'].longActive = False
      if case == 'standstill': cs.standstill = True
      if case == 'disagree': leads[1].dRel -= 1.
      if case == 'radar_error': radar.radarErrors = ['fault']
      if case == 'rapid': leads[0].aLeadK = leads[1].aLeadK = -3.5
      if case == 'nan': leads[1].modelProb = float('nan')
      if case == 'opening': leads[1].vRel = 1.
      if case == 'experimental': sm['controlsState'].experimentalMode = True
    p.mpc.prev_a[:] = cs.aEgo
    before = p.mpc.prev_a.copy()
    plan(p, sm, flags, monkeypatch, i)
    delta = p.mpc.params[:, 3] - before
    if i and case == 'confirmed':
      assert delta[0] == 0.
      if crawl:
        assert .04 < delta.max() <= .045001 and not np.any(delta[lp.T_IDXS_MPC >= 1.])
        assert p.mpc.yref[:, 0].min() < 0.
        assert np.all(p.mpc.params[:, 3] < 0.)
      else:
        assert -.055001 <= delta.min() < -.04 and not np.any(delta[lp.T_IDXS_MPC >= 1.5])
    elif i:
      assert p.slow_sample is None or case in ('jump', 'repeat', 'switch')
      if crawl:
        assert delta.max() <= 1e-6
        assert not np.any(p.mpc.yref[:, 0])
    else:
      assert not np.any(delta)


@pytest.mark.parametrize('case', ['near', 'weak_braking', 'moving', 'partial', 'hold', 'stopping', 'hard_model'])
def test_no_final_approach_relief(tmp_path, monkeypatch, case):
  p, sm, flags = approach(tmp_path, True)
  radar = sm['radarState']
  if case == 'near': radar.leadOne.dRel = radar.leadTwo.dRel = 5.95
  if case == 'weak_braking': sm['carState'].aEgo = -.2
  if case == 'moving':
    for lead in (radar.leadOne, radar.leadTwo):
      lead.vLead, lead.vRel = 1., -.5
  if case == 'partial': sm['frogpilotPlan'].trafficModeBlend = .9
  if case == 'hold': sm['carState'].brakeHoldActive = True
  if case == 'stopping': sm['controlsState'].longControlState = 'stopping'
  if case == 'hard_model': sm['modelV2'].action.desiredAcceleration = -2.
  for i in range(3):
    radar.mdMonoTime = 950_000_000 + i*50_000_000
    plan(p, sm, flags, monkeypatch, i)
    assert p.slow_sample is None


@pytest.mark.parametrize('delay', [.4, .8])
def test_final_approach_with_actuator_lag(tmp_path, monkeypatch, delay):
  p, sm, flags = approach(tmp_path, True)
  radar, cs = sm['radarState'], sm['carState']
  pm = Publisher()
  p.mpc.prev_a[:] = cs.aEgo
  flags.vEgoStopping = .25
  gap, request = 8., cs.aEgo
  for i in range(220):
    radar.mdMonoTime = 950_000_000 + i*50_000_000
    for lead in (radar.leadOne, radar.leadTwo):
      lead.dRel, lead.vRel = gap, -cs.vEgo
    sm['modelV2'].action.shouldStop = cs.vEgo < .3
    plan(p, sm, flags, monkeypatch, i)
    p.publish(False, False, sm, pm, flags)
    out = pm.message.longitudinalPlan
    assert pm.message.valid and not out.fcw
    request = request - .015 if out.shouldStop else out.aTarget
    assert -.95 < request < 0.
    sm['controlsState'].longControlState = 'stopping' if out.shouldStop else 'pid'
    accel = cs.aEgo + .05/(delay+.05)*(request-cs.aEgo)
    speed = max(0., cs.vEgo + .025*(accel+cs.aEgo))
    gap -= .025*(cs.vEgo+speed)
    cs.aEgo, cs.vEgo = accel, speed
    if speed < .01:
      break
  assert cs.vEgo < .01 and out.shouldStop
  assert 4. <= gap < 5.5


@pytest.mark.parametrize('delay', [.4, .8])
def test_stopped_lead_one_continuous_slowdown(tmp_path, monkeypatch, delay):
  p, sm, flags = traffic_inputs(tmp_path, speed=4.5, gap=18., relative=-4.5, accel=-1.1)
  cs, radar, fp, action = (sm['carState'], sm['radarState'], sm['frogpilotPlan'], sm['modelV2'].action)
  flags.vEgoStopping = .25
  pm = Publisher()
  p.mpc.prev_a[:] = cs.aEgo
  gap, request = 18., cs.aEgo
  first_adjustment = None
  slow_frames = 0
  for i in range(220):
    radar.mdMonoTime = 950_000_000 + i*50_000_000
    for lead in (radar.leadOne, radar.leadTwo):
      lead.dRel, lead.vRel = gap, -cs.vEgo
    action.shouldStop = cs.vEgo < .3
    action.desiredAcceleration = -min(3., cs.vEgo**2/(2.*max(.15, gap-5.)))
    fp.tFollow = 1. - (.5-.02*cs.vEgo)*min(1., (6.-cs.vEgo)/4.)
    plan(p, sm, flags, monkeypatch, i)
    p.publish(False, False, sm, pm, flags)
    out = pm.message.longitudinalPlan
    assert pm.message.valid and not out.fcw
    if np.any(p.mpc.yref[:, 0] < 0.) and first_adjustment is None:
      first_adjustment = cs.vEgo
    if cs.vEgo < .89408:  # 2 mph
      slow_frames += 1
    if cs.vEgo <= .4:
      assert p.slow_sample is None
    request = request - .015 if out.shouldStop else out.aTarget
    assert -1.2 < request < 0.
    sm['controlsState'].longControlState = 'stopping' if out.shouldStop else 'pid'
    accel = cs.aEgo + .05/(delay+.05)*(request-cs.aEgo)
    speed = max(0., cs.vEgo + .025*(accel+cs.aEgo))
    assert speed < cs.vEgo
    gap -= .025*(cs.vEgo+speed)
    cs.aEgo, cs.vEgo = accel, speed
    if speed < .01:
      break
  assert first_adjustment is not None and first_adjustment > 4.
  assert cs.vEgo < .01 and out.shouldStop
  assert 4. <= gap < 5.
  assert slow_frames*.05 < 2.
