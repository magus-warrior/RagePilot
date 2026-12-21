"""Aggressive radar handoff between city and freeway speeds."""
import numpy as np
import pytest

from openpilot.selfdrive.frogpilot.tests.test_camry_traffic_pickup import plan, traffic_inputs


@pytest.mark.parametrize("case", ["matched", "standard", "relaxed", "switch", "second", "history", "repeat",
                                   "weak", "coast", "braking", "gas", "close", "closing", "red", "traffic", "signal"])
def test_pullaway_needs_repeated_opening_with_full_clearance(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=19., gap=26., relative=.55, accel=.2)
  sm['frogpilotCarState'].trafficMode = False
  fp = sm['frogpilotPlan']
  fp.trafficModeBlend = 0.
  lead = sm['radarState'].leadTwo
  for i in range(2):
    p.a_desired = .2
    p.mpc.prev_a[:] = .2
    if i:
      if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
      if case == 'switch':
        for item in (lead, sm['radarState'].leadOne):
          item.radarTrackId += 1
      if case == 'second': lead.radarTrackId += 1
      if case == 'history': p.mpc.prev_a[3] = -.1
      if case == 'weak': lead.modelProb = .8
      if case == 'coast': sm['modelV2'].action.desiredAcceleration = -.02
      if case == 'braking': lead.aLeadK = -.1
      if case == 'gas': sm['carState'].gasPressed = True
      if case == 'close': lead.dRel = 25.
      if case == 'closing': lead.vLead, lead.vRel = 18.8, -.2
      if case == 'red': fp.redLight = True
      if case == 'traffic': sm['frogpilotCarState'].trafficMode = True
      if case == 'signal': sm['carState'].leftBlinker = True
    prev = p.mpc.prev_a.copy()
    plan(p, sm, flags, monkeypatch, 0 if case == 'repeat' else i)
    diff = p.mpc.params[:, 3] - prev
    if i and case == 'matched':
      assert 0. < max(diff) <= .030001 and min(diff) == diff[0] == diff[-1] == 0.
    else:
      assert max(diff) <= 1e-6


@pytest.mark.parametrize("case", ["matched", "repeat", "switch", "no_drop", "weak", "different", "coasting",
                                   "standard", "relaxed", "model_gas", "signal", "invalid", "far"])
def test_coasting_model_requires_confirmed_close_radar_braking(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=19., gap=26., relative=0., accel=0.)
  sm['frogpilotCarState'].trafficMode = False
  sm['frogpilotPlan'].trafficModeBlend = 0.
  lead = sm['radarState'].leadOne
  other = sm['radarState'].leadTwo
  for i in range(2):
    for z in (lead, other):
      z.aLeadK = -3.5
      if i and case != 'no_drop':
        z.vLeadK = z.vLead = 18.825
        z.vRel = -.175
    if i:
      if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
      if case == 'switch': lead.radarTrackId = other.radarTrackId = 15
      if case == 'weak': other.modelProb = .8
      if case == 'different': other.radarTrackId = 6
      if case == 'coasting': lead.aLeadK = other.aLeadK = 0.
      if case == 'model_gas': sm['modelV2'].action.desiredAcceleration = .05
      if case == 'signal': sm['carState'].leftBlinker = True
      if case == 'invalid': sm.valid['radarState'] = False
      if case == 'far': lead.dRel = other.dRel = 31.
    p.a_desired = 0.
    p.mpc.prev_a[:] = 0.
    plan(p, sm, flags, monkeypatch, 0 if case == 'repeat' else i)
    history = p.mpc.params[:, 3]
    if i and case == 'matched':
      assert -1.16 <= np.min(history) <= -1. and max(history) <= 0.
    else:
      np.testing.assert_allclose(history, 0., atol=1e-6)


@pytest.mark.parametrize("case", ["opening", "standard", "relaxed", "short", "stop", "slow_model", "narrow",
                                  "slowing", "closing", "traffic_transition", "other", "change", "braking",
                                  "signal", "repeated", "zero", "different_profile", "weak", "coast", "stale"])
def test_traffic_pickup_preserves_profile_and_requires_opening_on_both_returns(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=8., gap=17., relative=.65, accel=.25)
  model, fp = sm["modelV2"], sm["frogpilotPlan"]
  model.position.x = np.linspace(0., 65., 33).tolist()
  model.action.desiredAcceleration = -.25
  lead = sm['radarState'].leadTwo
  for i in range(2):
    p.a_desired = .25
    p.mpc.prev_a[:] = .25
    if i:
      if case in ("standard", "relaxed"): sm['controlsState'].personality = case
      if case == "short": model.position.x = np.linspace(0., 44., 33).tolist()
      if case == "stop": model.action.shouldStop = True
      if case == "slow_model": model.action.desiredAcceleration = -.6
      if case == "narrow": lead.dRel = 14.5
      if case == "slowing": lead.aLeadK = -.1
      if case == "closing": lead.vLead, lead.vRel = 7.9, -.1
      if case == "traffic_transition": fp.trafficModeBlend = .7
      if case == "other": lead.radarTrackId += 1
      if case == "change": sm['radarState'].leadOne.radarTrackId = lead.radarTrackId = 22
      if case == "braking": p.mpc.prev_a[3] = -.1
      if case == "signal": sm['carState'].rightBlinker = True
      if case == "zero": p.a_desired = 0.
      if case == "different_profile": fp.tFollow = .85
      if case == "weak": lead.modelProb = .8
      if case == "coast": sm['frogpilotCarState'].forceCoast = True
    prev = p.mpc.prev_a.copy()
    plan(p, sm, flags, monkeypatch, {"repeated": 0, "stale": 4}.get(case, i) if i else 0)
    delta = p.mpc.params[:, 3] - prev
    if i and case == "opening":
      assert 0. < max(delta) <= .030001 and min(delta) == delta[0] == delta[-1] == 0.
    else:
      assert max(delta) <= 1e-6


@pytest.mark.parametrize('case', ['close', 'standard', 'relaxed', 'traffic', 'invalid', 'braking', 'weak',
                                  'no_match', 'wide_gap', 'turn', 'model_gas', 'driver', 'signal', 'low_speed'])
def test_aggressive_short_gap_projection(tmp_path, monkeypatch, case):
  speed = 11. if case == 'low_speed' else 14.5
  p, sm, flags = traffic_inputs(tmp_path, speed=speed, gap=9.8, relative=.25, accel=.8)
  sm['frogpilotCarState'].trafficMode = case == 'traffic'
  sm['frogpilotPlan'].trafficModeBlend = 0.
  sm['frogpilotPlan'].tFollow = 1.
  radar = sm['radarState']
  action = sm['modelV2'].action
  action.desiredAcceleration = -.7
  action.desiredCurvature = 0.
  for lead in (radar.leadOne, radar.leadTwo):
    lead.aLeadTau = .01
  if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
  if case == 'invalid': sm.valid = {**sm.valid, 'radarState': False}
  if case == 'braking': radar.leadTwo.aLeadK = -1.
  if case == 'weak': radar.leadOne.modelProb = .8
  if case == 'no_match': radar.leadTwo.status = False
  if case == 'wide_gap': radar.leadTwo.dRel = speed + 1.
  if case == 'turn': action.desiredCurvature = .01
  if case == 'model_gas': action.desiredAcceleration = .1
  if case == 'driver': sm['carState'].steeringPressed = True
  if case == 'signal': sm['carState'].leftBlinker = True
  paths = []
  original = p.mpc.process_lead

  def record(lead, *args, **kwargs):
    result = original(lead, *args, **kwargs)
    paths.append(result)
    return result

  monkeypatch.setattr(p.mpc, 'process_lead', record)
  plan(p, sm, flags, monkeypatch, 0)
  assert len(paths) == 2
  for path, lead in zip(paths, (radar.leadOne, radar.leadTwo)):
    baseline = original(lead)
    if case == 'close':
      np.testing.assert_array_equal(path[0], baseline[0])
      assert np.all(path[1:, 1] < baseline[1:, 1])
      np.testing.assert_allclose(path[:, 1], lead.vLead)
      assert lead.aLeadK == pytest.approx(.8)
    else:
      np.testing.assert_array_equal(path, baseline)


def test_lead_projection_preserves_braking_and_ignores_invalid_weights(tmp_path):
  p, sm, _ = traffic_inputs(tmp_path, speed=14.5, gap=9.8, relative=.25, accel=.8)
  lead = sm['radarState'].leadOne
  for weight in (-.1, 1.1, float('nan')):
    np.testing.assert_array_equal(p.mpc.process_lead(lead, weight), p.mpc.process_lead(lead))
  lead.aLeadK = -2.
  np.testing.assert_array_equal(p.mpc.process_lead(lead, 0.), p.mpc.process_lead(lead))
