"""Full Traffic Mode on the radar-equipped Camry."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.frogpilot.tests.test_camry_pickup import pickup_inputs


def traffic_inputs(tmp_path, speed=8., gap=17., relative=0., accel=0.):
  fixture, sm, flags = pickup_inputs(tmp_path)
  sm['frogpilotCarState'].trafficMode = True
  sm['frogpilotPlan'].trafficModeBlend = 1.
  sm['carState'].vEgo, sm['carState'].aEgo = speed, accel
  sm['modelV2'].action.desiredAcceleration = accel
  for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
    lead.vLeadK = lead.vLead = speed + relative
    lead.dRel, lead.vRel, lead.aLeadK = gap, relative, max(accel, 0.)
  return lp.LongitudinalPlanner(fixture.CP, init_v=speed, init_a=accel), sm, flags


def plan(p, sm, flags, monkeypatch, index):
  stamp = 1_000_000_000 + index*50_000_000
  monkeypatch.setattr(lp, 'time', SimpleNamespace(monotonic_ns=lambda: stamp+5_000_000))
  sm.logMonoTime = dict.fromkeys(sm, stamp)
  p.update(False, sm, flags)
  assert p.mpc.solution_status == 0


@pytest.mark.parametrize('reason', ['eligible', 'standard', 'relaxed', 'brake', 'gas', 'override', 'inactive', 'off', 'partial',
                                    'red', 'stop', 'signal', 'turn', 'invalid', 'stale', 'repeat', 'switch', 'conflict',
                                    'braking', 'weak', 'close', 'nan', 'radar_error'])
def test_traffic_confirmation_and_immediate_cancellation(tmp_path, reason):
  p, sm, _ = traffic_inputs(tmp_path, relative=1.)
  cs, fp, radar, action = sm['carState'], sm['frogpilotPlan'], sm['radarState'], sm['modelV2'].action
  sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000)
  assert p._traffic_response(sm, 8., 22., 1_005_000_000) == (0., 0.)
  sm.logMonoTime = dict.fromkeys(sm, 1_050_000_000)
  if reason in ('standard', 'relaxed'): sm['controlsState'].personality = reason
  if reason == 'brake': cs.brakePressed = True
  if reason == 'gas': cs.gasPressed = True
  if reason == 'override': cs.steeringPressed = True
  if reason == 'inactive': sm['carControl'].longActive = False
  if reason == 'off': sm['frogpilotCarState'].trafficMode = False
  if reason == 'partial': fp.trafficModeBlend = .99
  if reason == 'red': fp.redLight = True
  if reason == 'stop': action.shouldStop = True
  if reason == 'signal': cs.leftBlinker = True
  if reason == 'turn': action.desiredCurvature = .01
  if reason == 'invalid': sm.valid = {**sm.valid, 'modelV2': False}
  if reason == 'stale': sm.logMonoTime['carState'] -= 101_000_000
  if reason == 'repeat': sm.logMonoTime['radarState'] = 1_000_000_000
  if reason == 'switch': radar.leadOne.radarTrackId += 1
  if reason == 'conflict': radar.leadTwo.dRel -= 1.
  if reason == 'braking': radar.leadTwo.aLeadK = -.2
  if reason == 'weak': radar.leadTwo.modelProb = .8
  if reason == 'close': radar.leadOne.dRel = radar.leadTwo.dRel = 12.
  if reason == 'nan': action.desiredAcceleration = float('nan')
  if reason == 'radar_error': radar.radarErrors = ['fault']
  assert p._traffic_response(sm, 8., 22., 1_055_000_000) == ((1., 1.) if reason == 'eligible' else (0., 0.))


def test_traffic_changes_only_soft_distance_reference(tmp_path, monkeypatch):
  p, sm, flags = traffic_inputs(tmp_path)
  base = lp.LongitudinalPlanner(p.CP, init_v=8.)
  for i in range(2):
    base.traffic_radar = None
    previous_speed = p.mpc.v_solution.copy()
    plan(base, sm, flags, monkeypatch, i)
    plan(p, sm, flags, monkeypatch, i)
    np.testing.assert_allclose(p.mpc.params, base.mpc.params)
    # Cruise limits the first step. Only the radar-limited part of the
    # horizon gets a one-metre reduction on the second observation.
    metres = (base.mpc.yref[:, 0] - p.mpc.yref[:, 0]) * (np.maximum(previous_speed, 0.) + 10.)
    assert metres[0] == 0.
    assert metres[-1] == pytest.approx(float(i))
    assert np.all(np.isclose(metres, 0.) | np.isclose(metres, float(i)))
    assert sm['frogpilotPlan'].tFollow == 1.


def test_gentle_approach_fades_before_standstill(tmp_path):
  _, sm, _ = traffic_inputs(tmp_path, .8, 7.5, -.8, -.3)
  leads = sm['radarState'].leadOne, sm['radarState'].leadTwo
  leads[1].modelProb = 0.
  offset, opening = lp.traffic_lead_response(leads, .8, .52, -.3, -.3)
  assert .6 < offset < .8 and opening == 0.
  for speed in (.25, 0.):
    for lead in leads:
      lead.vRel = -speed
    assert lp.traffic_lead_response(leads, speed, .52, -.3, -.3) == (0., 0.)
  for lead in leads:
    lead.vRel, lead.dRel = -.8, 5.5
  assert lp.traffic_lead_response(leads, .8, .52, -.3, -.3) == (0., 0.)


def test_traffic_opening_budget_reverts_on_cut_in(tmp_path, monkeypatch):
  p, sm, flags = traffic_inputs(tmp_path, 3.2, 13., 2., 1.6)
  sm['modelV2'].action.desiredCurvature = .0026
  for i, cap in enumerate([1.7, 2., 1.7]):
    if i == 2:
      sm['radarState'].leadTwo.dRel = 9.
    plan(p, sm, flags, monkeypatch, i)
    assert p.model_accel_limits[1] == pytest.approx(cap)
