from math import exp
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.car.toyota.interface import CarInterface
from openpilot.selfdrive.frogpilot.tests.test_camry_lane_reference import lane, tick
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import setup_mode


def carrot():
  c, cs = setup_mode('apex')
  tune = c.CP.lateralTuning.torque
  tune.ki, tune.kf = .1, 1.
  c.LaC.camry_ci = CarInterface.__new__(CarInterface)
  c.LaC.update_live_torque_params(1.8, .07, .14)
  c.LaC.set_mode('carrot')
  c.starpilot_path_recovery = c.LaC.recovery
  cs.aEgo = 0.
  return c, cs


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('speed', [3., 16., 31.])
def test_carrot_model_path(monkeypatch, side, speed):
  c, cs = carrot()
  cs.vEgo = speed
  for i in range(180):
    md = lane(i // 5, offset=-side * .25)
    md.action.desiredCurvature = side * .001
    if i > 120:
      md.laneLines = []
      cs.leftBlinker = True
    c.desired_curvature = tick(monkeypatch, c, cs, i, md)
    assert c.desired_curvature == pytest.approx(side * .001 * (1. - exp(-.1 * (i + 1))))
    assert not c.LaC.recovery.status['lane_reference_active']


def test_carrot_tune_isolation():
  c, _ = carrot()
  planner = c.LaC.carrot
  assert planner.tune.latAccelFactor == 2.35
  live = NS(useParams=False, latAccelFactorFiltered=2., latAccelOffsetFiltered=.02, frictionCoefficientFiltered=.11)
  c.sm['liveTorqueParameters'] = live
  planner.update_tune(c.sm)
  assert planner.tune.latAccelFactor == 2.35
  live.useParams = True
  planner.update_tune(c.sm)
  assert planner.tune.latAccelFactor == 2.
  assert c.LaC.torque_params.latAccelFactor == 1.8


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('veto', ['driver', 'fault', 'can', 'inactive'])
def test_carrot_torque(side, veto):
  c, cs = carrot()
  vm = NS(calc_curvature=lambda *args: 0., get_steer_from_curvature=lambda *args: 0.)
  cs.vEgo = 20.

  def command(active):
    return c.LaC.steer(active, cs, 0., vm, NS(angleOffsetDeg=0., roll=0.), False,
                       side * .0005, side * .0005, False, .3, None, None, None, True, None)[0]

  error = .0005 * (20**2 + 10**2) / 2.35
  ff = .2 / 2.35 + .12 * .2 / .3
  assert command(True) == pytest.approx(-side * (error * 1.001 + ff))
  cs.steeringPressed, cs.steeringTorque = veto == 'driver', side
  cs.steerFaultTemporary = veto == 'fault'
  cs.canValid = veto != 'can'
  assert command(veto != 'inactive') == 0.
  assert c.LaC.carrot.pid.i == 0.
