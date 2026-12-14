"""Camry moving reference, acceleration history and per-lead measurements."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.frogpilot.diagnostics import radar_leads
from openpilot.selfdrive.frogpilot.tests.test_camry_freeway_following import freeway_case


@pytest.mark.parametrize('case', [
  'excess', 'matched', 'small', 'closing', 'slowing', 'second', 'weak', 'cut', 'brake', 'gas', 'signal',
  'standard', 'relaxed', 'headway', 'traffic', 'age', 'radar', 'coast', 'inactive', 'model', 'curve',
  'predicted_braking', 'zero', 'display', 'invalid', 'stopped', 'duplicate', 'stale', 'fast', 'slow',
])
def test_confirmed_freeway_excess_only_changes_positive_accel_history(tmp_path, monkeypatch, case):
  p, sm, toggles = freeway_case(tmp_path)
  cs, controls, fp, model, radar = (sm[k] for k in ('carState', 'controlsState', 'frogpilotPlan', 'modelV2', 'radarState'))
  lead = radar.leadOne
  cs.aEgo = 0.
  lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = 36., 28., 0., 0.
  monkeypatch.setattr(lp, 'time', SimpleNamespace(monotonic_ns=lambda: 1_055_000_000))
  p.mpc.prev_a[:] = .02
  p.update(False, sm, toggles)
  np.testing.assert_allclose(p.mpc.params[:, 3], .02)
  sm.logMonoTime = dict.fromkeys(sm, 1_050_000_000)
  if case == 'matched': lead.dRel = 32.
  if case == 'small': lead.dRel = 32.2
  if case == 'closing': lead.dRel, lead.vLead, lead.vRel = 33., 27.7, -.3
  if case == 'slowing': lead.aLeadK = -.01
  if case == 'second':
    radar.leadTwo = radar.leadOne
    radar.leadTwo.aLeadK = -1.
  if case == 'weak': lead.modelProb = .89
  if case == 'cut': lead.radarTrackId += 1
  if case == 'brake': cs.brakePressed = True
  if case == 'gas': cs.gasPressed = True
  if case == 'signal': cs.rightBlinker = True
  if case in ('standard', 'relaxed'): controls.personality = case
  if case == 'headway': fp.tFollow = 1.25
  if case == 'traffic': fp.trafficModeBlend = 1.
  if case == 'age': sm.logMonoTime['carState'] -= 150_000_000
  if case == 'radar': lead.radar = False
  if case == 'coast': sm['frogpilotCarState'].forceCoast = True
  if case == 'inactive': sm['carControl'].longActive = False
  if case == 'model': model.action.shouldStop = True
  if case == 'curve': model.action.desiredCurvature = .003
  if case == 'display': cs.vEgoCluster = 28.5
  if case == 'invalid': sm.valid['radarState'] = False
  if case == 'stopped': lead.vLead = 0.
  if case == 'duplicate': sm.logMonoTime['radarState'] -= 50_000_000
  if case == 'stale': sm.logMonoTime['radarState'] -= 200_000_000
  if case == 'fast': cs.vEgo = 36.
  if case == 'slow': cs.vEgo = 20.
  p.a_desired = 0.
  p.mpc.prev_a[:] = 0. if case == 'zero' else .02
  if case == 'predicted_braking': p.mpc.prev_a[2] = -.01
  original = p.mpc.prev_a.copy()
  p.update(False, sm, toggles)
  assert p.mpc.solution_status == 0
  applied = p.mpc.params[:, 3]
  np.testing.assert_allclose(p.mpc.params[:, 4], fp.tFollow)
  if case in ('excess', 'display'):
    assert np.max(applied - original) == pytest.approx(.015, abs=.00001)
    np.testing.assert_allclose(applied[lp.T_IDXS_MPC >= 2.], .02)
    assert applied[0] == original[0]
  else:
    np.testing.assert_array_equal(applied, original)


def test_time_gap_uses_fresh_radar_and_vehicle_speed(tmp_path):
  _, sm, _ = freeway_case(tmp_path)
  lead = sm['radarState'].leadOne
  lead.dRel = 34.
  assert radar_leads(sm, 1.05, 30.)[0]['time_gap_s'] == pytest.approx(1.13333)
  assert radar_leads(sm, 1.05, 0.)[0]['time_gap_s'] is None
  assert radar_leads(sm, 1.05, None)[0]['time_gap_s'] is None
  assert radar_leads(sm, 1.25, 30.) is None
  lead.radar = False
  assert radar_leads(sm, 1.05, 30.)[0]['time_gap_s'] is None
