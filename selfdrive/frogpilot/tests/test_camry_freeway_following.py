"""Exercise the Camry planner with fresh freeway radar updates and the native solver."""
import numpy as np
import pytest

from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LEAD_ACCEL_TAU
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.frogpilot.tests.test_frogpilot_moving_profile_gap import highway_case
from openpilot.selfdrive.frogpilot.tests.test_starpilot_planner import Publisher
from openpilot.selfdrive.modeld.constants import ModelConstants


def freeway_case(tmp_path):
  planner, sm, toggles = highway_case(tmp_path)
  cs = sm['carState']
  cs.gearShifter, cs.canValid = 'drive', True
  sm['modelV2'].action.desiredAcceleration = 0.
  sm['frogpilotPlan'].speedJerk = 2.5
  lead = sm['radarState'].leadOne
  lead.dRel, lead.vLead, lead.aLeadK = 36., 28.3, .1
  sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000)
  return planner, sm, toggles


@pytest.mark.parametrize('case', ['clear', 'braking', 'spike', 'flat', 'standard', 'relaxed', 'time', 'slow', 'speed_cap', 'stationary',
                                  'traffic', 'disabled', 'pedal', 'brake', 'blinker', 'lane_change', 'stop', 'red', 'coast',
                                  'slow_model', 'bad_model', 'invalid', 'stale', 'repeated', 'lost', 'cut_in', 'another',
                                  'close', 'closing', 'weak', 'vision', 'off_lane', 'slowing', 'experimental', 'strong_brake'])
def test_freeway_history_only_changes_with_clear_paired_radar(tmp_path, case):
  p, sm, toggles = freeway_case(tmp_path)
  cs, plan, controls, model = (sm[k] for k in ('carState', 'frogpilotPlan', 'controlsState', 'modelV2'))
  lead = sm['radarState'].leadOne
  if case == 'another':
    other = sm['radarState'].leadTwo
    other.status = other.radar = True
    other.radarTrackId, other.modelProb, other.dRel, other.vLead = 22, 1., 35., 27.5
  if case in ('braking', 'flat'):
    lead.dRel, lead.vLead, lead.aLeadK = 32., 27.6, -3.5
  p.a_desired = -.1
  p.mpc.prev_a[:] = -.1
  p.update(False, sm, toggles)
  np.testing.assert_allclose(p.mpc.params[:, 3], -.1)
  sm.logMonoTime = dict.fromkeys(sm, 1_050_000_000)
  if case in ('braking', 'spike'):
    lead.dRel, lead.vLead, lead.aLeadK = 32., 27.4, -3.5
  elif case in ('standard', 'relaxed'):
    controls.personality = case
  elif case == 'time':
    plan.tFollow = 1.25
  elif case == 'slow':
    cs.vEgo = 21.
  elif case == 'speed_cap':
    plan.vCruise = 28.
  elif case == 'stationary':
    lead.vLead = 0.
  elif case == 'traffic':
    sm['frogpilotCarState'].trafficMode = True
  elif case == 'disabled':
    sm['carControl'].longActive = False
  elif case == 'pedal':
    cs.gasPressed = True
  elif case == 'brake':
    cs.brakePressed = True
  elif case == 'blinker':
    cs.rightBlinker = True
  elif case == 'lane_change':
    model.meta.laneChangeState = 'laneChangeStarting'
  elif case == 'stop':
    model.action.shouldStop = True
  elif case == 'red':
    plan.redLight = True
  elif case == 'coast':
    sm['frogpilotCarState'].forceCoast = True
  elif case == 'slow_model':
    model.action.desiredAcceleration = -.5
  elif case == 'bad_model':
    model.action.longitudinalValid = False
  elif case == 'invalid':
    sm.valid['radarState'] = False
  elif case == 'stale':
    sm.logMonoTime['modelV2'] += 150_000_000
  elif case == 'repeated':
    sm.logMonoTime['radarState'] -= 50_000_000
  elif case == 'lost':
    lead.status = False
  elif case == 'cut_in':
    lead.radarTrackId += 1
  elif case == 'close':
    lead.dRel = 33.
  elif case == 'closing':
    lead.vLead = 27.9
  elif case == 'weak':
    lead.modelProb = .9
  elif case == 'vision':
    lead.radar = False
  elif case == 'off_lane':
    lead.yRel = 1.2
  elif case == 'slowing':
    lead.aLeadK = -.2
  elif case == 'experimental':
    controls.experimentalMode = True
  initial = -.5 if case == 'strong_brake' else -.1
  p.a_desired = initial
  p.mpc.prev_a[:] = initial
  p.update(False, sm, toggles)
  assert p.mpc.solution_status == 0
  np.testing.assert_allclose(p.mpc.params[:, 4], plan.tFollow)
  history = p.mpc.params[:, 3]
  assert history[0] == pytest.approx(initial)
  if case == 'clear':
    assert initial < history[-1] <= 0.
  elif case == 'braking':
    assert plan.minAcceleration <= history[-1] < initial
  else:
    np.testing.assert_allclose(history, initial)


def test_freeway_braking_with_delayed_response(tmp_path):
  fixture, sm, toggles = freeway_case(tmp_path)
  speed = 31.2928
  p = LongitudinalPlanner(fixture.CP, init_v=speed)
  pm = Publisher()
  cs, plan, model = (sm[k] for k in ('carState', 'frogpilotPlan', 'modelV2'))
  sm['controlsState'].vCruise = 120.
  plan.vCruise, plan.maxAcceleration = 120. / 3.6, 1.
  lead = sm['radarState'].leadOne
  gap, lead_speed, accel = speed + 4., speed, 0.
  tau = FirstOrderFilter(LEAD_ACCEL_TAU, .45, .05)
  actuator = FirstOrderFilter(0., .30, .05)
  for frame in range(380):
    sm.logMonoTime = dict.fromkeys(sm, 1_000_000_000 + frame * 50_000_000)
    cs.vEgo = cs.vEgoCluster = speed
    cs.aEgo = accel
    model.velocity.x = [speed] * 33
    model.position.x = (np.asarray(ModelConstants.T_IDXS) * speed).tolist()
    lead.dRel, lead.vLead, lead.vLeadK, lead.vRel = gap, lead_speed, lead_speed, lead_speed - speed
    lead.aLeadK = -3.5 if frame >= 30 and lead_speed > 0. else 0.
    if lead.aLeadK < 0.:
      tau.update(0.)
    else:
      tau.x = LEAD_ACCEL_TAU
    lead.aLeadTau = float(tau.x)
    p.update(False, sm, toggles)
    p.publish(False, False, sm, pm, toggles)
    assert pm.message.valid and p.mpc.solution_status == 0
    out = pm.message.longitudinalPlan
    next_accel = actuator.update(min(-.5, out.aTarget) if out.shouldStop else out.aTarget)
    next_speed = max(0., speed + (accel + next_accel) * .025)
    next_lead = max(0., lead_speed + lead.aLeadK * .05)
    gap += (lead_speed + next_lead - speed - next_speed) * .025
    assert gap > 2.
    speed, lead_speed, accel = next_speed, next_lead, next_accel
  assert speed < .3
