"""Camry ordinary-lane recovery and Aggressive moving traffic regressions."""
import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.frogpilot.tests.test_camry_traffic_pickup import plan, traffic_inputs
from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import model
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['clear', 'blind', 'limited', 'inexact', 'early', 'stale', 'jump', 'weak',
                                  'reversed', 'signal', 'override', 'frame_loss', 'invalid', 'small_path'])
def test_recheck_gradual_two_line_drift(side, case):
  r = ModelPathRecovery()
  # A gradual 12 cm drift spans more than the constant-offset window.
  # Interrupt steering briefly so the ordinary ramp cannot already be active.
  for i in range(111):
    offset = .18 + .006 * (i//5)
    if case == 'jump' and 70 <= i < 75: offset += .1
    if case == 'reversed' and 70 <= i < 75: offset *= -1.
    m = model(offset=side*offset, path_bias=-side*(.13 if case == 'small_path' else .21))
    if case == 'weak' and 70 <= i < 75: m.laneLineProbs[1] = .8
    kwargs = dict(clearance_allowed=i >= (105 if case == 'early' else 100) and case != 'blind',
                  valid=not (case == 'invalid' and i == 70), override=case == 'override' and i == 70,
                  blinker=case == 'signal' and i == 70, speed=10.)
    if case == 'stale' and i == 110: kwargs['model_time'] = 9.
    if case == 'frame_loss' and 70 <= i < 75: kwargs['model_valid'] = False
    value = paired_step(r, m, i, error=60 if i == 80 else int(case == 'inexact' and i == 110),
                        blocked=case == 'limited' and i == 110, **kwargs)
    if i < 110 or case != 'clear':
      assert value == 0.
    else:
      assert side * value == pytest.approx(.000003)
      assert r.status['persistent_lane_ticks'] == 1
      assert paired_step(r, m, 111, speed=10., blocked=True) == 0.
      assert paired_step(r, m, 112, speed=10.) == 0.


def radar_tick(p, sm, i):
  stamp = 1_000_000_000 + i*50_000_000
  sm.logMonoTime = dict.fromkeys(sm, stamp)
  return p._traffic_response(sm, sm['carState'].vEgo, 22., stamp+5_000_000)


@pytest.mark.parametrize('case', ['eligible', 'partial', 'standard', 'relaxed', 'switch', 'brake', 'gas', 'signal', 'red',
                                  'stop', 'no_radar', 'low_prob', 'disagree', 'closing', 'lead_brake', 'model_brake', 'invalid'])
def test_moving_buffer_requires_sustained_traffic_match(tmp_path, case):
  p, sm, _ = traffic_inputs(tmp_path)
  radar, fp, cs = sm['radarState'], sm['frogpilotPlan'], sm['carState']
  offsets = [radar_tick(p, sm, i)[0] for i in range(145)]
  assert offsets[:2] == [0., 1.]
  assert offsets[-1] == pytest.approx(lp.STOP_DISTANCE - lp.TRAFFIC_MOVING_BUFFER)
  assert max(np.diff(offsets[1:])) <= .015001
  if case == 'partial': fp.trafficModeBlend = .9
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'switch': radar.leadOne.radarTrackId += 1
  if case == 'brake': cs.brakePressed = True
  if case == 'gas': cs.gasPressed = True
  if case == 'signal': cs.leftBlinker = True
  if case == 'red': fp.redLight = True
  if case == 'stop': sm['modelV2'].action.shouldStop = True
  if case == 'no_radar': radar.leadOne.radar = False
  if case == 'low_prob': radar.leadOne.modelProb = .8
  if case == 'disagree': radar.leadTwo.dRel -= 1.
  if case == 'closing': radar.leadTwo.vLead -= .8
  if case == 'lead_brake': radar.leadTwo.aLeadK = -.4
  if case == 'model_brake': sm['modelV2'].action.desiredAcceleration = -.1
  if case == 'invalid': radar.leadOne.vLead = float('nan')
  assert radar_tick(p, sm, 145)[0] == (2. if case == 'eligible' else 0.)
  assert fp.tFollow == 1.


@pytest.mark.parametrize('opening', [False, True])
@pytest.mark.parametrize('case', ['confirmed', 'track', 'repeat', 'other_lead', 'model', 'invalid', 'pedal', 'stop', 'standard'])
def test_preview_requires_agreement_and_fresh_returns(tmp_path, opening, case):
  p, sm, _ = traffic_inputs(tmp_path, speed=6., gap=16. if opening else 11.,
                            relative=2.4 if opening else -1.3, accel=-.6)
  a, b = sm['radarState'].leadOne, sm['radarState'].leadTwo
  a.aLeadK = b.aLeadK = -.4
  action = sm['modelV2'].action
  action.desiredAcceleration = .2 if opening else -1.25
  radar_tick(p, sm, 0)
  assert p.traffic_preview == (0., 0.)
  if case == 'track': a.radarTrackId += 1
  if case == 'other_lead': b.vRel = 0.
  if case == 'model': action.desiredAcceleration = 0.
  if case == 'invalid': a.aLeadK = float('nan')
  if case == 'pedal': sm['carState'].brakePressed = True
  if case == 'stop': action.shouldStop = True
  if case == 'standard': sm['controlsState'].personality = 'standard'
  radar_tick(p, sm, int(case != 'repeat'))
  brake, release = p.traffic_preview
  if case != 'confirmed':
    assert brake == release == 0.
  elif opening:
    assert brake == 0. and 0. < release <= 1.
  else:
    assert release == 0. and .6 < brake <= lp.TRAFFIC_LEAD_MAX_DECEL


def test_steady_gap_only_changes_comfort_reference(tmp_path, monkeypatch):
  p, sm, flags = traffic_inputs(tmp_path)
  for i in range(145):
    radar_tick(p, sm, i)
  base = lp.LongitudinalPlanner(p.CP, init_v=8.)
  for planner in (base, p):
    plan(planner, sm, flags, monkeypatch, 145)
  np.testing.assert_array_equal(p.mpc.params, base.mpc.params)
  reduction = (base.mpc.yref[:, 0] - p.mpc.yref[:, 0]) * 10.
  assert np.max(reduction) == pytest.approx(2.)


@pytest.mark.parametrize('speed, expected', [(3., 0.), (4., 0.), (5., 2.), (8., 2.), (10.5, 2.), (11.25, 1.), (12., 0.), (14., 0.)])
def test_moving_allowance_has_no_overlap_with_crawl_or_road_speed(tmp_path, speed, expected):
  _, sm, _ = traffic_inputs(tmp_path, speed=speed, gap=20.)
  a, b = sm['radarState'].leadOne, sm['radarState'].leadTwo
  assert lp.traffic_history_weights((a, b), speed, 1., 0., 0.) == (expected, 0., 0.)
  a.aLeadK = b.aLeadK = 1.1
  assert lp.traffic_history_weights((a, b), speed, 1., 0., .5) == (0., 0., 0.)


def test_preview_retains_stronger_braking_and_cancels_on_transition(tmp_path, monkeypatch):
  p, sm, flags = traffic_inputs(tmp_path, gap=12., relative=-1.3, accel=-.6)
  a, b = sm['radarState'].leadOne, sm['radarState'].leadTwo
  a.aLeadK = b.aLeadK = -.4
  sm['modelV2'].action.desiredAcceleration = -1.25
  plan(p, sm, flags, monkeypatch, 0)
  history = np.full_like(p.mpc.prev_a, -1.8)
  p.mpc.prev_a = history.copy()
  plan(p, sm, flags, monkeypatch, 1)
  assert p.traffic_preview[0] > 0.
  np.testing.assert_allclose(p.mpc.params[:, 3], history)
  sm['controlsState'].experimentalMode = True
  plan(p, sm, flags, monkeypatch, 2)
  assert p.traffic_radar is None and p.traffic_preview == (0., 0.)


def test_moving_buffer_fades_with_the_stopping_distance_difference(tmp_path):
  _, sm, _ = traffic_inputs(tmp_path, speed=10., relative=-.15)
  a, b = sm['radarState'].leadOne, sm['radarState'].leadTwo
  assert lp.traffic_history_weights((a, b), 10., 1., 0., 0.) == (0., 0., 0.)
  for lead in (a, b):
    lead.vLead = 5. + lead.vRel
  allowance, brake, release = lp.traffic_history_weights((a, b), 5., 1., 0., 0.)
  assert 0. < allowance < 2. and brake == release == 0.
