from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.frogpilot.tests.test_camry_traffic_pickup import plan, traffic_inputs


@pytest.mark.parametrize('case', ['eligible', 'repeat', 'stale', 'switch', 'conflict', 'braking', 'close', 'history',
                                  'standard', 'relaxed', 'stop', 'pedal', 'curve', 'traffic', 'disabled', 'closing'])
def test_gap_recovery(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=16., gap=33., relative=0., accel=.35)
  radar, fp, model = sm['radarState'], sm['frogpilotPlan'], sm['modelV2']
  sm['frogpilotCarState'].trafficMode = False
  fp.trafficModeBlend = 0.
  model.position.x = np.linspace(0., 160., 33).tolist()
  model.action.desiredAcceleration = -.12
  for i in range(2):
    radar.mdMonoTime = 950_000_000 + i * 50_000_000
    p.mpc.prev_a[:] = .35
    if i:
      if case == 'repeat': radar.mdMonoTime -= 50_000_000
      if case == 'stale': radar.mdMonoTime -= 200_000_000
      if case == 'switch':
        for lead in (radar.leadOne, radar.leadTwo):
          lead.radarTrackId += 1
      if case == 'conflict': radar.leadTwo.dRel = 24.
      if case == 'braking': radar.leadTwo.aLeadK = -.2
      if case == 'close': radar.leadOne.dRel = radar.leadTwo.dRel = 23.
      if case == 'history': p.mpc.prev_a[3] = -.1
      if case in ('standard', 'relaxed'): sm['controlsState'].personality = case
      if case == 'stop': model.action.shouldStop = True
      if case == 'pedal': sm['carState'].gasPressed = True
      if case == 'curve': model.action.desiredCurvature = .005
      if case == 'traffic': sm['frogpilotCarState'].trafficMode = True
      if case == 'disabled': flags.ragepilot_responsive_takeoff = False
      if case == 'closing':
        for lead in (radar.leadOne, radar.leadTwo):
          lead.vLead, lead.vRel = 15., -1.
    old = p.mpc.prev_a.copy()
    plan(p, sm, flags, monkeypatch, i)
    delta = p.mpc.params[:, 3] - old
    if i and case == 'eligible':
      assert .03 < delta.max() <= .06
      assert delta[0] == 0. and not np.any(delta[lp.T_IDXS_MPC >= 1.6])
    else:
      assert delta.max() <= 1e-6


@pytest.mark.parametrize('case', ['confirmed', 'single', 'switch', 'weak', 'stationary_speed', 'model', 'repeated', 'far', 'neutral', 'stale_frame'])
def test_recovery_braking_requires_confirmation(tmp_path, monkeypatch, case):
  p, sm, flags = traffic_inputs(tmp_path, speed=16., gap=32., accel=.4)
  sm['frogpilotCarState'].trafficMode = False
  sm['frogpilotPlan'].trafficModeBlend = 0.
  sm['modelV2'].action.desiredAcceleration = -3.5
  radar = sm['radarState']
  p.lead_one, p.lead_two = radar.leadOne, radar.leadTwo
  for i in range(2):
    stamp = 1_000_000_000 + (0 if case == 'repeated' else i)*50_000_000
    monkeypatch.setattr(lp, 'time', SimpleNamespace(monotonic_ns=lambda: stamp+5_000_000))
    sm.logMonoTime = dict.fromkeys(sm, stamp)
    radar.mdMonoTime = 950_000_000 if case == 'stale_frame' else stamp - 50_000_000
    for lead in (radar.leadOne, radar.leadTwo):
      lead.aLeadK = -3.5
      lead.vRel = -.175*i if case != 'stationary_speed' else 0.
      if case == 'neutral':
        lead.vRel -= .5
        sm['modelV2'].action.desiredAcceleration = 0.
      lead.vLead = lead.vLeadK = 16. + lead.vRel
      if case == 'switch' and i:
        lead.radarTrackId += 1
      if case == 'far':
        lead.dRel = 45.
    if case == 'weak': radar.leadTwo.modelProb = .7
    if case == 'single': radar.leadTwo.status = False
    if case == 'model': sm['modelV2'].action.desiredAcceleration = 0.
    preview = p._rolling_brake(sm, 16., stamp)
    if i and case in ('confirmed', 'neutral'):
      assert 0. < preview <= .5
    else:
      assert preview == 0.
