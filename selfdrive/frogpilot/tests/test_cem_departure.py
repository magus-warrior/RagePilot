"""Standstill CEM must distinguish a departing queue from an approaching stop."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.toad_modeld.starpilot_controls.conditional_experimental_mode import ConditionalExperimentalMode


def departure():
  cem = ConditionalExperimentalMode.__new__(ConditionalExperimentalMode)
  cem.starpilot_planner = NS(model_stopped=True, starpilot_vcruise=NS(stop_sign_confirmed=False, forcing_stop=False),
                             frogpilot_vcruise=NS(forcing_stop=False, map_stop_constraint=None),
                             toggles=NS(ragepilot_responsive_takeoff=True, ragepilot_improved_stop_and_go=True))
  cem.standstill_stop_reason = None
  cem.standstill_stop_release_pending = True
  cem.prev_standstill_stop_hold = cem.stop_light_detected = False
  def lead(track, gap, probability):
    return NS(status=True, radar=True, radarTrackId=track, dRel=gap, yRel=-.1, vLead=1.2, vRel=1.2,
              aLeadK=.65, modelProb=probability)
  sm = dict(carState=NS(standstill=True, gasPressed=False, brakePressed=False, canValid=True, vEgo=0.,
                        leftBlinker=False, rightBlinker=False, steeringPressed=False, steeringAngleDeg=-9.,
                        brakeHoldActive=False, parkingBrake=False, gearShifter='drive'),
            controlsState=NS(enabled=True, experimentalMode=False, personality='aggressive', longControlState='pid', forceDecel=False),
            starpilotCarState=NS(dashboardStopSign=0, trafficModeEnabled=True, forceCoast=False),
            carControl=NS(longActive=True, actuators=NS(accel=.18)),
            carParams=NS(carFingerprint='TOYOTA_CAMRY_TSS2', openpilotLongitudinalControl=True),
            radarState=NS(leadOne=lead(3215, 4.94, 0.), leadTwo=lead(3416, 6.03, .99), radarErrors=[]),
            modelV2=NS(action=NS(shouldStop=False, longitudinalValid=True, desiredAcceleration=.26, desiredCurvature=.0017),
                       meta=NS(laneChangeState='off', turnDirection='none'),
                       position=NS(x=[.4*t*t for t in ModelConstants.T_IDXS])))
  return cem, sm


@pytest.mark.parametrize('near_match', [True, False])
def test_short_moving_path_after_release(near_match):
  cem, sm = departure()
  if near_match:
    sm['radarState'].leadOne.modelProb = .99
    sm['radarState'].leadTwo.status = False
  assert not cem.get_standstill_stop_hold(sm, True)
  assert cem.standstill_stop_reason is None


@pytest.mark.parametrize('case', ['hold', 'unreleased', 'stop', 'invalid', 'flat', 'radar', 'stale', 'unmatched', 'near',
                                  'braking', 'coast', 'sign', 'light', 'forced', 'map', 'driver', 'inactive', 'standard',
                                  'stopping', 'experimental', 'disabled', 'brake', 'unknown', 'slow'])
def test_stop_evidence_wins(case):
  cem, sm = departure()
  radar, model = sm['radarState'], sm['modelV2']
  if case == 'hold': cem.prev_standstill_stop_hold = True
  if case == 'unreleased': cem.standstill_stop_release_pending = False
  if case == 'stop': model.action.shouldStop = True
  if case == 'invalid': model.action.longitudinalValid = False
  if case == 'flat': model.position.x[-1] = model.position.x[-2]
  if case == 'radar': radar.radarErrors = ['fault']
  if case == 'stale': sm['radarState'] = None
  if case == 'unmatched': radar.leadTwo.modelProb = .3
  if case == 'near': radar.leadOne.dRel = 3.5
  if case == 'braking': radar.leadOne.aLeadK = -.5
  if case == 'coast': sm['starpilotCarState'].forceCoast = True
  if case == 'sign': sm['starpilotCarState'].dashboardStopSign = 1
  if case == 'light': cem.stop_light_detected = True
  if case == 'forced': cem.starpilot_planner.frogpilot_vcruise.forcing_stop = True
  if case == 'map': cem.starpilot_planner.frogpilot_vcruise.map_stop_constraint = NS(active=True)
  if case == 'driver': sm['carState'].steeringPressed = True
  if case == 'inactive': sm['carControl'].longActive = False
  if case == 'standard': sm['controlsState'].personality = 'standard'
  if case == 'stopping': sm['controlsState'].longControlState = 'stopping'
  if case == 'experimental': sm['controlsState'].experimentalMode = True
  if case == 'disabled': cem.starpilot_planner.toggles.ragepilot_responsive_takeoff = False
  if case == 'brake': sm['carState'].brakePressed = True
  if case == 'unknown': radar.leadOne.vLead = float('nan')
  if case == 'slow': radar.leadOne.vLead = .05
  assert cem.get_standstill_stop_hold(sm, True)


def test_automatic_mode_does_not_reenter_after_queue_moves(tmp_path):
  from openpilot.selfdrive.frogpilot.tests.test_starpilot_controls import controls_setup
  ctx, parent, _, sm, toggles, nav = controls_setup(tmp_path, speed=0., force=False)
  ctx.cp = NS(carFingerprint='TOYOTA_CAMRY_TSS2', openpilotLongitudinalControl=True)
  parent.frogpilot_vcruise.forcing_stop = False
  parent.frogpilot_vcruise.map_stop_constraint = None
  toggles.ragepilot_responsive_takeoff = True
  cs, ctl, cc, fc, model, radar = (sm[k] for k in ('carState', 'controlsState', 'carControl', 'frogpilotCarState', 'modelV2', 'radarState'))
  cs.standstill = cs.canValid = ctl.enabled = fc.trafficMode = cc.longActive = True
  cs.gearShifter = 'drive'
  ctl.personality = 'aggressive'
  ctl.longControlState = 'pid'
  cc.actuators.accel = .22
  lead = radar.leadOne
  lead.status = lead.radar = True
  lead.radarTrackId = 3215
  lead.modelProb, lead.yRel, lead.dRel, lead.vLead, lead.vRel, lead.aLeadK = .999, .15, 4.36, 1.1, 1.1, .7
  model.action.longitudinalValid = True
  model.action.shouldStop = False
  model.action.desiredAcceleration = .25
  model.action.desiredCurvature = 0.
  parent.lead_one = lead

  def stopped(length, fresh=True):
    model.position.x = [float(length*(t/10.)**2) for t in ModelConstants.T_IDXS]
    parent.model_length, parent.model_stopped = length, length < 50.
    ctx.prepare(cs, ctl, fc, nav, model, cc, toggles, fresh_radar=radar if fresh else None)
    ctx.update_mode(0., 30., True)
    ctl.experimentalMode = ctx.starpilot_cem.experimental_mode
    return ctl.experimentalMode

  assert stopped(10.)
  assert not stopped(53.)
  assert not stopped(49.)
  assert not stopped(40.)
  assert stopped(40., fresh=False)
  assert stopped(40.)
