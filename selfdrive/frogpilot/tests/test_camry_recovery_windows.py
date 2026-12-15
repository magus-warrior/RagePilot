"""Regression coverage for Camry Traffic Mode and interrupted lane measurements."""
import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.frogpilot.tests.test_camry_traffic_pickup import plan, traffic_inputs
from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import model
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['clear', 'weak', 'inexact', 'blocked', 'blind', 'inactive', 'signal', 'override', 'two_strong',
                                  'jump', 'unpaired', 'stale', 'too_soon'])
def test_moderate_bias_requires_full_window_after_dip(side, case):
  r, m = ModelPathRecovery(), model(offset=.22*side, path_bias=-.16*side)
  for i in range(60):
    m.laneLineProbs[1] = (.79 if case == 'weak' else .82) if i < (55 if case == 'two_strong' else 50) else .94
    kwargs = {}
    if i == 40:
      if case == 'blind': kwargs['clearance_allowed'] = False
      if case == 'inactive': kwargs['active'] = False
      if case == 'signal': kwargs['blinker'] = True
      if case == 'override': kwargs['override'] = True
      if case == 'stale': kwargs['model_time'] = 10.
      if case == 'unpaired': kwargs['valid'] = False
      if case == 'jump': m = model(offset=.34*side, path_bias=-.16*side)
    assert paired_step(r, m, i, **kwargs) == 0.
  extra = dict(model_time=10.59) if case == 'too_soon' else {}
  trim = paired_step(r, m, 60, error=int(case == 'inexact'), blocked=case == 'blocked', **extra)
  if case == 'clear':
    assert 0. < side*trim*15**2 <= .000451
  else:
    assert trim == 0.


@pytest.mark.parametrize('case', ['opening', 'matched', 'closing', 'lead_brake', 'short', 'model_brake', 'weak', 'limit'])
def test_high_traffic_speed_requires_opening_and_room(tmp_path, case):
  speed = 14. if case == 'limit' else 12.5
  delta = {'matched': 0., 'closing': -.1}.get(case, 1.)
  _, sm, _ = traffic_inputs(tmp_path, speed, 18.5 if case == 'short' else 21., delta)
  a, b = sm['radarState'].leadOne, sm['radarState'].leadTwo
  if case == 'lead_brake': b.aLeadK = -.1
  if case == 'weak': a.modelProb = .7
  result = lp.traffic_lead_response((a, b), speed, 1., 0., -.01 if case == 'model_brake' else .1)
  if case == 'opening':
    assert result == pytest.approx((.875, 1.))
  else:
    assert result == (0., 0.)


@pytest.mark.parametrize('case', ['duplicate', 'no_vision', 'disagree', 'near', 'track_change', 'stopped', 'model_stop',
                                  'brake', 'zero_accel', 'standard', 'relaxed', 'weak', 'old_braking'])
def test_rolling_duplicate_only_advances_existing_positive_plan(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, 2.8, 12., 2., 1.2)
  radar = sm['radarState']
  radar.leadOne.modelProb = 0.
  plan(p, sm, flags, monkeypatch, 0)
  if case == 'no_vision': radar.leadTwo.modelProb = 0.
  if case == 'disagree': radar.leadTwo.dRel += .5
  if case == 'near': radar.leadOne.dRel = radar.leadTwo.dRel = 10.
  if case == 'track_change': radar.leadOne.radarTrackId += 1
  if case == 'stopped': sm['carState'].standstill = True
  if case == 'model_stop': sm['modelV2'].action.shouldStop = True
  if case == 'brake': sm['carState'].brakePressed = True
  if case == 'zero_accel': sm['carState'].aEgo = 0.
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'weak': radar.leadOne.modelProb = .7
  history = np.minimum(lp.T_IDXS_MPC*.6, 1.)
  if case == 'old_braking': history[3] = -.1
  p.mpc.prev_a = history.copy()
  plan(p, sm, flags, monkeypatch, 1)
  assert p.model_accel_limits[1] <= 1.7
  applied = p.mpc.params[:, 3]
  if case == 'duplicate':
    assert applied[0] == history[0] and applied.max() == history.max()
    assert np.max(applied-history) == pytest.approx(.025)
  else:
    np.testing.assert_allclose(applied, history)


@pytest.mark.parametrize('case', ['opening', 'closing', 'braking', 'slow_model', 'strong_plan', 'stale'])
def test_only_ease_residual_braking_on_reconfirmed_opening(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, 8., 17., 1.)
  sm['modelV2'].action.desiredAcceleration = .3
  plan(p, sm, flags, monkeypatch, 0)
  if case == 'closing':
    for lead in (sm['radarState'].leadOne, sm['radarState'].leadTwo):
      lead.vRel, lead.vLead = -.2, 7.8
  if case == 'braking': sm['radarState'].leadOne.aLeadK = -.1
  if case == 'slow_model': sm['modelV2'].action.desiredAcceleration = 0.
  p.a_desired = -.3 if case == 'strong_plan' else -.15
  p.mpc.prev_a[:] = p.a_desired
  plan(p, sm, flags, monkeypatch, 4 if case == 'stale' else 1)
  applied = p.mpc.params[:, 3]
  assert applied[0] == pytest.approx(-.3 if case == 'strong_plan' else -.15)
  assert np.all(applied <= 1e-9)
  if case == 'opening':
    assert max(applied) == pytest.approx(0.)
  else:
    assert max(applied) < -.01
