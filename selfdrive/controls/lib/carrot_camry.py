"""Default Camry torque steering from ajouatom/openpilot 62d00432.

UseLaneLineSpeed, NNFF, NNFFLite and LateralTorqueCustom default to zero.
The host retains Toyota command limits, fault handling and driver handoff.
"""
from math import degrees, exp, isfinite, radians
from types import SimpleNamespace

import numpy as np

from cereal import log
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.car.interfaces import LatControlInputs
from openpilot.selfdrive.controls.lib.pid import PIDController
from openpilot.selfdrive.controls.lib.vehicle_model import ACCELERATION_DUE_TO_GRAVITY


class CarrotCamry:
  def __init__(self, tune, ci, stock):
    self.pid = PIDController(tune.kp, tune.ki, k_f=tune.kf, pos_limit=1., neg_limit=-1.)
    self.convert = ci.torque_from_lateral_accel()
    self.tune = SimpleNamespace(latAccelFactor=stock[0], friction=stock[1],
                                latAccelOffset=0., steeringAngleDeadzoneDeg=tune.steeringAngleDeadzoneDeg)

  def update_tune(self, sm):
    live = sm['liveTorqueParameters']
    if sm.all_checks(['liveTorqueParameters']) and live.useParams:
      factor, offset, friction = live.latAccelFactorFiltered, live.latAccelOffsetFiltered, live.frictionCoefficientFiltered
      if all(map(isfinite, (factor, offset, friction))) and factor > 0. and friction >= 0.:
        self.tune.latAccelFactor, self.tune.latAccelOffset, self.tune.friction = factor, offset, friction

  @staticmethod
  def curvature(model, previous):
    # CarrotPilot's model branch uses a fixed time constant, independent of LatSmoothSec.
    alpha = 1. - exp(-DT_CTRL / .1)
    return alpha * model.action.desiredCurvature + (1. - alpha) * previous

  def steer(self, host, active, cs, vm, params, limited, curvature, clipped, delay):
    state = log.ControlsState.LateralTorqueState.new_message()
    if not active or cs.steerFaultTemporary or cs.steerFaultPermanent or not cs.canValid:
      self.pid.reset()
      return host.yield_to_driver(0., False, cs, delay), float(cs.steeringAngleDeg), state
    v = cs.vEgo
    tune = self.tune
    angle = degrees(vm.get_steer_from_curvature(-curvature, v, params.roll)) + params.angleOffsetDeg
    actual = -vm.calc_curvature(radians(cs.steeringAngleDeg - params.angleOffsetDeg), v, params.roll)
    deadzone = abs(vm.calc_curvature(radians(tune.steeringAngleDeadzoneDeg), v, 0.)) * v**2
    roll = params.roll * ACCELERATION_DUE_TO_GRAVITY
    scale = v**2 + np.interp(v, [0, 10, 20, 30], [15, 13, 10, 5])**2

    def torque(accel, friction=False):
      inputs = LatControlInputs(accel, roll, v, cs.aEgo)
      return self.convert(inputs, tune, (curvature - actual) * v**2, deadzone, friction, friction)

    state.error = float(torque(curvature * scale) - torque(actual * scale))
    ff = torque(curvature * v**2 - roll, True)
    freeze = limited or cs.steeringPressed or v < 5 or host.driver_hold_frames or host.return_limit is not None
    raw = -self.pid.update(state.error, feedforward=ff, speed=v, freeze_integrator=freeze)
    steer = host.yield_to_driver(raw, True, cs, delay)
    if steer != raw:
      self.pid.i = 0.
    state.active = True
    state.p, state.i, state.d, state.f = map(float, (self.pid.p, self.pid.i, self.pid.d, self.pid.f))
    state.output = float(steer)
    state.actualLateralAccel = float(actual * v**2)
    state.desiredLateralAccel = float(curvature * v**2)
    state.saturated = bool(host._check_saturation(abs(raw) > .999, cs, limited, clipped))
    return float(steer), float(angle), state
