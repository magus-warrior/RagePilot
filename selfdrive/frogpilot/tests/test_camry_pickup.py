"""Camry Sport rolling launch and cancellation in the active ACC planner."""
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.frogpilot.tests.test_camry_freeway_following import freeway_case, Publisher


def pickup_inputs(tmp_path):
  p, sm, flags = freeway_case(tmp_path)
  flags.ragepilot_responsive_takeoff, flags.ragepilot_takeoff_style = True, 'planner'
  flags.acceleration_profile, flags.human_acceleration, flags.map_acceleration = 2, True, False
  cs, plan, radar = sm['carState'], sm['frogpilotPlan'], sm['radarState']
  cs.vEgo, cs.aEgo, cs.standstill = 5., 1.65, False
  plan.vCruise, plan.tFollow, plan.maxAcceleration = 22., 1., 2.2
  sm['controlsState'].vCruise = 79.2
  sm['modelV2'].action.desiredAcceleration = 1.6
  for lead in [radar.leadOne, radar.leadTwo]:
    lead.status = lead.radar = True
    lead.radarTrackId, lead.dRel, lead.vLead, lead.aLeadK, lead.modelProb = 5, 16., 8., 1.4, .99
    lead.vRel, lead.aLeadTau = 3., 1.5
  return p, sm, flags


@pytest.mark.parametrize('reason', ['opening', 'empty', 'standard', 'relaxed', 'coast', 'curve', 'stale', 'invalid', 'close',
                                    'braking', 'cut_in', 'uncertain', 'model_stop', 'brake', 'gas', 'red', 'forcing', 'pedal',
                                    'stopped', 'turn', 'weak', 'inactive', 'experimental', 'near_target', 'map', 'off', 'nan',
                                    'weak_radar', 'slow', 'fast', 'signal', 'blinker', 'stale_plan', 'different_target'])
def test_pickup_eligibility(tmp_path, reason):
  p, sm, flags = pickup_inputs(tmp_path)
  cs, plan, radar, ctrl, model = (sm[s] for s in ('carState','frogpilotPlan','radarState','controlsState','modelV2'))
  angle, speed, target = 0., 5., 22.
  if reason == 'empty': radar.leadOne.status = radar.leadTwo.status = False
  if reason in ('standard', 'relaxed'): ctrl.personality = reason
  if reason == 'coast': sm['frogpilotCarState'].forceCoast = True
  if reason == 'curve': angle = 7.
  if reason == 'stale': sm.logMonoTime['radarState'] -= 101_000_000
  if reason == 'stale_plan': sm.logMonoTime['frogpilotPlan'] -= 101_000_000
  if reason == 'invalid': sm.valid = {**sm.valid, 'modelV2': False}
  if reason == 'close': radar.leadOne.dRel = 12.
  if reason == 'braking': radar.leadOne.aLeadK = -.2
  if reason == 'cut_in': radar.leadTwo.vLead = 3.
  if reason == 'uncertain': radar.leadTwo.radar = False
  if reason == 'model_stop': model.action.shouldStop = True
  if reason == 'brake': cs.brakePressed = True
  if reason == 'gas': cs.gasPressed = True
  if reason == 'red': plan.redLight = True
  if reason == 'forcing': ctrl.forceDecel = True
  if reason == 'pedal': cs.brakeHoldActive = True
  if reason == 'stopped': cs.standstill = True
  if reason == 'turn': model.action.desiredCurvature = .003
  if reason == 'weak': model.action.desiredAcceleration = .1
  if reason == 'inactive': sm['carControl'].longActive = False
  if reason == 'experimental': ctrl.experimentalMode = True
  if reason == 'near_target': target = plan.vCruise = 9.
  if reason == 'map': flags.map_acceleration = True
  if reason == 'off': flags.ragepilot_responsive_takeoff = False
  if reason == 'nan': radar.leadOne.dRel = float('nan')
  if reason == 'weak_radar': radar.leadOne.modelProb = .91
  if reason == 'slow': speed = 2.
  if reason == 'fast': speed = 11.
  if reason == 'signal': model.meta.laneChangeState = 'preLaneChange'
  if reason == 'blinker': cs.leftBlinker = True
  if reason == 'different_target': plan.vCruise = 17.
  result = lp.camry_pickup_allowance(sm, flags, speed, target, angle, 1_010_000_000)
  assert result == (.3 if reason in ('opening', 'empty') else 0.)


@pytest.mark.parametrize('with_lead, traffic', [(True, True), (True, False), (False, False)])
def test_solver_preserves_profile_and_revokes_extra_budget(tmp_path, monkeypatch, with_lead, traffic):
  fixture, sm, flags = pickup_inputs(tmp_path)
  p = lp.LongitudinalPlanner(fixture.CP, init_v=5., init_a=1.65)
  now = [1_000_000_000]
  monkeypatch.setattr(lp, 'time', SimpleNamespace(monotonic_ns=lambda: now[0]))
  pm = Publisher()
  radar = sm['radarState']
  sm['frogpilotPlan'].trafficModeBlend = float(traffic)
  sm['frogpilotCarState'].trafficMode = traffic
  radar.leadOne.status = radar.leadTwo.status = with_lead
  for i in range(24):
    now[0] += 50_000_000
    sm.logMonoTime = dict.fromkeys(sm, now[0])
    # Advance both cars and their separation on each 50 ms plan.
    t = i * .05
    sm['carState'].vEgo = 5. + 1.7*t
    for lead in (radar.leadOne, radar.leadTwo):
      lead.aLeadK = 1.80 if traffic else 1.40
      lead.vLead = lead.vLeadK = 8. + lead.aLeadK*t
      # Radar decay from the sustained departure at 13:05:13.720.
      lead.aLeadTau = .00076 if traffic else 1.5
      lead.vRel = lead.vLead - sm['carState'].vEgo
      lead.dRel = 16. + 3.*t + .5*(lead.aLeadK-1.7)*t*t
    if i >= 20:
      radar.leadTwo.status = True
      radar.leadTwo.aLeadK = -2.
      radar.leadTwo.vLead = radar.leadTwo.vLeadK = 4.
      radar.leadTwo.vRel = 4. - sm['carState'].vEgo
      radar.leadTwo.dRel = 10.
    p.update(False, sm, flags)
    p.publish(False, False, sm, pm, flags)
    assert pm.message.valid and p.mpc.solution_status == 0
    assert p.model_accel_limits[1] == pytest.approx(2. if i < 20 else 1.7)
    assert sm['frogpilotPlan'].tFollow == 1.
    if i == 19:
      # The lead optimizer may request less than the cruise ceiling.
      if with_lead and not traffic:
        assert 0. < pm.message.longitudinalPlan.aTarget < 1.7
      else:
        assert 1.7 < pm.message.longitudinalPlan.aTarget < 2.01
    if i == 23: assert pm.message.longitudinalPlan.aTarget < 1.7
