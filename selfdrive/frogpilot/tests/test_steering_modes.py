"""Exercise the selectors through the same curvature path used by controlsd."""
from types import SimpleNamespace as NS

import pytest

from openpilot.common.params import Params, ParamKeyType
from openpilot.selfdrive.controls.lib.ragepilot_camry import (LaneMidpointController, RagePilotController,
                                                               STEERING_MODE_KEY, SteadyLaneReference, steering_mode)
from openpilot.selfdrive.frogpilot.tests.test_camry_lane_reference import lane, record, setup, tick
from openpilot.selfdrive.frogpilot.tests.test_ragepilot_camry import fixture
from openpilot.selfdrive.toad_modeld.path_recovery import PathRecovery


def setup_mode(mode):
  controls, cs = setup()
  controls.CP, _ = fixture()
  controls.LaC = RagePilotController(controls.CP, None, mode=mode)
  controls.camry_lane = controls.LaC.lane
  controls.starpilot_path_recovery = controls.LaC.recovery
  return controls, cs


@pytest.mark.parametrize('value,expected', [(None, 'apex'), (b'apex', 'apex'), (b'pulse', 'pulse'),
                                            (b'solo', 'solo'), (b'unknown', 'solo')])
def test_saved_mode(value, expected):
  assert steering_mode(NS(get=lambda _: value)) == expected


def test_preference_survives_manager_transition(tmp_path):
  params = Params(str(tmp_path))
  assert steering_mode(params) == 'apex'
  for mode in ('solo', 'pulse', 'apex'):
    params.put(STEERING_MODE_KEY, mode)
    params.clear_all(ParamKeyType.CLEAR_ON_MANAGER_START)
    assert steering_mode(params) == mode


@pytest.mark.parametrize('side', [-1., 1.])
def test_apex_acquires_absolute_lane_target(monkeypatch, side):
  results = []
  for model_accel in (-.10, .10):
    c, cs = setup_mode('apex')
    for i in range(220):
      m = lane(i//5, offset=side*.12, width=3.5)
      m.action.desiredCurvature = model_accel/cs.vEgo**2
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
    assert isinstance(c.camry_lane, LaneMidpointController)
    assert c.camry_lane.active and c.camry_lane.weight == 1.
    assert c.starpilot_path_recovery.status['centering_mode'] == 'apex'
    assert c.starpilot_path_recovery.status['path_recovery_version'] == PathRecovery.VERSION
    results.append(c.desired_curvature)
  assert results[0]*side > 0.
  assert results[0] == pytest.approx(results[1], abs=1e-10)


@pytest.mark.parametrize('mode', ['solo', 'pulse'])
def test_model_only_or_existing_corrections(monkeypatch, mode):
  c, cs = setup_mode(mode)
  for i in range(100):
    m = lane(i//5, offset=.20)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
  status = c.starpilot_path_recovery.status
  assert status['centering_mode'] == mode
  assert status['path_recovery_version'] == PathRecovery.VERSION
  if mode == 'pulse':
    assert status['lane_reference_neutral_mps2'] == c.camry_lane.neutral
  else:
    assert 'lane_reference_neutral_mps2' not in status
  assert isinstance(c.camry_lane, SteadyLaneReference)
  assert c.camry_lane.active == (mode == 'pulse')
  assert (c.desired_curvature == m.action.desiredCurvature) == (mode == 'solo')


@pytest.mark.parametrize('veto', ['driver', 'signal', 'brake', 'stale', 'disagreement', 'path_bias'])
def test_apex_immediate_veto(monkeypatch, veto):
  c, cs = setup_mode('apex')
  for i in range(180):
    m = lane(i//5, offset=.12, width=3.5)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
  assert c.camry_lane.active and c.camry_lane.weight == 1.
  m = lane(36, offset=.12, width=3.5)
  if veto == 'driver':
    cs.steeringPressed = True
  elif veto == 'signal':
    cs.leftBlinker = True
  elif veto == 'brake':
    cs.brakePressed = True
  elif veto == 'disagreement':
    m.action.desiredCurvature = -.8/cs.vEgo**2
  elif veto == 'path_bias':
    m = lane(36, offset=.12, width=3.5, predicted=1.)
  selected = tick(monkeypatch, c, cs, 180, m, stale=veto == 'stale')
  assert not c.camry_lane.active and not c.camry_lane.holding
  assert selected == pytest.approx(m.action.desiredCurvature)


@pytest.mark.parametrize('side', [-1., 1.])
def test_apex_holds_the_midpoint_against_a_steady_push(side):
  # The shared lane motion estimate learns the push. The earlier separate
  # integral left about 2.5 cm of mean offset in this case.
  from statistics import mean
  from openpilot.tools.ragepilot_centering_sim import DT, run
  samples = run(controller='apex', speed=20., seconds=90., preferred=side*.22, push=side*.05, tilt=.002)
  tail = [row[0] for row in samples[round(40./DT):]]
  assert abs(mean(tail)) < .025
  assert mean(value*value for value in tail)**.5 < .04


def test_apex_and_pulse_share_one_motion_estimate():
  from openpilot.selfdrive.controls.lib.ragepilot_camry import LaneMotion, SteadyLaneReference
  assert LaneMidpointController._tracking_rate is SteadyLaneReference._tracking_rate is LaneMotion._tracking_rate
  assert LaneMidpointController.RESPONSE < SteadyLaneReference.RESPONSE
