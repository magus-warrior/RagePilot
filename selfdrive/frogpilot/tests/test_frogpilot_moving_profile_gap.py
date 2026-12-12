import numpy as np
import pytest

from cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib import longitudinal_planner
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LEAD_ACCEL_TAU, MAX_MOVING_COMFORT_REDUCTION, STOP_DISTANCE
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.frogpilot.tests.test_starpilot_planner import Publisher, planner_setup


def highway_case(tmp_path, personality='aggressive', headway=1.):
  fixture, sm, toggles = planner_setup(tmp_path)
  p = LongitudinalPlanner(fixture.core.CP.original, init_v=28.)
  sm.logMonoTime = {'modelV2': 1_000_000_000, 'radarState': 950_000_000}
  cs, cc, controls, fp = (sm[s] for s in ('carState', 'carControl', 'controlsState', 'frogpilotPlan'))
  cs.vEgo = 28.
  cc.longActive = True
  controls.personality = personality
  controls.vCruise = 115.2
  fp.vCruise, fp.tFollow = 32., headway
  fp.minAcceleration, fp.maxAcceleration = -2.4, 1.2
  model = sm['modelV2']
  model.meta.disengagePredictions.gasPressProbs = [1.] * 6
  lead = sm['radarState'].leadOne
  lead.status = lead.radar = True
  lead.radarTrackId = 12
  lead.modelProb, lead.aLeadTau = 1., 1.5
  lead.dRel, lead.vLead = 28. * headway + 6., 28.
  return p, sm, toggles


def test_moving_gap_changes_comfort_reference_only(tmp_path):
  candidate, sm, toggles = highway_case(tmp_path)
  baseline, base_sm, base_toggles = highway_case(tmp_path)
  base_sm['carControl'].longActive = False
  candidate.update(False, sm, toggles)
  baseline.update(False, base_sm, base_toggles)
  assert candidate.mpc.yref[0, 0] == pytest.approx(-MAX_MOVING_COMFORT_REDUCTION / 38.)
  assert baseline.mpc.yref[0, 0] == 0.
  np.testing.assert_array_equal(candidate.mpc.params, baseline.mpc.params)


def test_experimental_publish_converts_the_selected_numpy_acceleration(tmp_path, monkeypatch):
  p, sm, toggles = highway_case(tmp_path)
  sm['controlsState'].experimentalMode = True
  sm['modelV2'].action.desiredAcceleration = 0.
  toggles.toadpilot_modern_longitudinal = False
  monkeypatch.setattr(longitudinal_planner, 'get_accel_from_plan',
                      lambda *args, **kwargs: (np.float64(-.44656746), np.bool_(False)))
  p.update(False, sm, toggles)
  pm = Publisher()
  p.publish(False, False, sm, pm, toggles)
  assert pm.message.valid
  assert pm.message.longitudinalPlan.aTarget == pytest.approx(-.44656746)
  assert not pm.message.longitudinalPlan.shouldStop


@pytest.mark.parametrize('personality,headway', [('aggressive', 1.), ('standard', 1.25), ('relaxed', 1.75)])
def test_steady_highway_gap_tracks_the_configured_personality(tmp_path, personality, headway):
  p, sm, toggles = highway_case(tmp_path, personality, headway)
  lead, cs = sm['radarState'].leadOne, sm['carState']
  pm = Publisher()
  for _ in range(680):
    p.update(False, sm, toggles)
    p.publish(False, False, sm, pm, toggles)
    assert p.mpc.solution_status == 0
    a = pm.message.longitudinalPlan.aTarget
    next_speed = cs.vEgo + a * .05
    lead.dRel += (lead.vLead - (cs.vEgo + next_speed) / 2.) * .05
    cs.vEgo, cs.aEgo = next_speed, a
  assert cs.vEgo == pytest.approx(28., abs=.2)
  assert lead.dRel == pytest.approx(headway * 28. + STOP_DISTANCE - MAX_MOVING_COMFORT_REDUCTION, abs=1.1)


@pytest.mark.parametrize('lead_decel,required_gap', [(2.2, 4.), (3.5, 2.)])
def test_profile_gap_yields_to_a_braking_lead_from_highway_speed(tmp_path, lead_decel, required_gap):
  p, sm, toggles = highway_case(tmp_path)
  lead, cs = sm['radarState'].leadOne, sm['carState']
  lead.dRel -= MAX_MOVING_COMFORT_REDUCTION
  pm = Publisher()
  minimum_gap = lead.dRel
  # radard decays the acceleration time constant while observing sustained braking.
  tau = FirstOrderFilter(LEAD_ACCEL_TAU, .45, .05)
  for frame in range(450):
    lead.aLeadK = -lead_decel if frame >= 25 and lead.vLead > 0. else 0.
    if lead.aLeadK < 0.:
      tau.update(0.)
    else:
      tau.x = LEAD_ACCEL_TAU
    lead.aLeadTau = float(tau.x)
    p.update(False, sm, toggles)
    p.publish(False, False, sm, pm, toggles)
    assert p.mpc.solution_status == 0
    if lead.aLeadK < 0.:
      np.testing.assert_array_equal(p.mpc.yref[:, 0], 0.)
    plan = pm.message.longitudinalPlan
    a = min(-.5, plan.aTarget) if plan.shouldStop else plan.aTarget
    next_ego = max(0., cs.vEgo + a * .05)
    next_lead = max(0., lead.vLead + lead.aLeadK * .05)
    lead.dRel += (lead.vLead + next_lead - cs.vEgo - next_ego) * .025
    minimum_gap = min(minimum_gap, lead.dRel)
    lead.vLead, cs.vEgo, cs.aEgo = next_lead, next_ego, a
  assert minimum_gap > required_gap
  assert cs.vEgo < .3


@pytest.mark.parametrize('block', ['stationary', 'lead_brake', 'closing', 'pulling_away', 'inside_gap', 'unmatched', 'off_lane',
                                    'no_radar', 'force_decel', 'stop_sign', 'experimental', 'invalid_radar', 'old_radar', 'crawl'])
def test_moving_gap_restores_the_full_reference_on_approach_or_stop(tmp_path, block):
  p, sm, toggles = highway_case(tmp_path)
  p.update(False, sm, toggles)
  assert p.mpc.yref[0, 0] < 0.
  lead = sm['radarState'].leadOne
  if block == 'stationary':
    lead.vLead = 0.
  elif block == 'lead_brake':
    lead.aLeadK = -1.2
  elif block == 'closing':
    lead.vLead = 25.
  elif block == 'pulling_away':
    lead.vLead = 31.
  elif block == 'inside_gap':
    lead.dRel = 24.
  elif block == 'unmatched':
    lead.modelProb = 0.
  elif block == 'off_lane':
    lead.yRel = 1.2
  elif block == 'no_radar':
    lead.radar = False
  elif block == 'force_decel':
    sm['controlsState'].forceDecel = True
  elif block == 'stop_sign':
    sm['frogpilotPlan'].stopSignConfirmed = True
  elif block == 'experimental':
    sm['controlsState'].experimentalMode = True
  elif block == 'invalid_radar':
    sm.valid = {**sm.valid, 'radarState': False}
  elif block == 'old_radar':
    sm.logMonoTime['radarState'] -= 250_000_000
  elif block == 'crawl':
    lead.vLead = sm['carState'].vEgo = 1.5
  p.update(False, sm, toggles)
  np.testing.assert_array_equal(p.mpc.yref[:, 0], 0.)
