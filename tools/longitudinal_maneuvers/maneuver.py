"""Offline Camry closed loop adapted from commaai/openpilot 4f3eb3f8.
Copyright (c) 2018, Comma.ai, Inc. See the repository LICENSE.
"""
from dataclasses import dataclass
import math

import numpy as np

from cereal import car
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car import gen_empty_fingerprint
from openpilot.selfdrive.car.toyota.interface import CarInterface
from openpilot.selfdrive.car.toyota.values import CAR
from openpilot.selfdrive.controls.lib.drive_helpers import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import KalmanParams, RADAR_TO_CAMERA, Track
from openpilot.selfdrive.frogpilot.tests.test_new_upstream_features import planner_fixture
from openpilot.selfdrive.modeld.constants import ModelConstants


LEAD_STEPS = np.rint(np.asarray(ModelConstants.LEAD_T_IDXS) / DT_MDL).astype(int)


@dataclass(frozen=True)
class Result:
  min_gap: float
  final_speed: float
  final_accel: float
  max_wait: float
  peak_braking: float


class Publisher:
  """Keep the real planner's output in memory, without opening any sockets."""
  def send(self, service, message):
    assert service == 'longitudinalPlan' and message.valid
    self.plan = message.longitudinalPlan


class Maneuver:
  def __init__(self, title, duration, **kwargs):
    self.name = f"{title} / {kwargs.get('personality', 'aggressive')}" + (" / force decel" if kwargs.get("force_decel") else "")
    self.duration = duration
    self.settings = kwargs
    self.force_decel = kwargs.get("force_decel", False)
    self.ensure_start = kwargs.get("ensure_start", False)

  def evaluate(self, tmp_path):
    return Simulation(self.duration, self.settings).run(tmp_path)


class Simulation:
  """One run owns its solver, synthetic car state, and radar filter."""
  def __init__(self, duration, kwargs):
    initial_v_ego = kwargs.get("initial_speed", 0.0)
    initial_x_lead = kwargs.get("initial_distance_lead", 200.0)

    breakpoints = kwargs.get("breakpoints", [0.0, duration])
    v_lead_values = kwargs.get("speed_lead_values", [0.0] * len(breakpoints))
    v_cruise_values = kwargs.get("cruise_values", [50.0] * len(breakpoints))

    self.enabled = kwargs.get("enabled", True)
    self.personality = kwargs.get("personality", "aggressive")
    self.force_decel = kwargs.get("force_decel", False)

    # eval
    self.ensure_start = kwargs.get("ensure_start", False)

    # perception
    self.lead_relevancy = kwargs.get("lead_relevancy", False)
    self.only_lead2 = kwargs.get("only_lead2", False)
    self.only_radar = kwargs.get("only_radar", False)
    prob_lead_values = kwargs.get("prob_lead_values", [1.0] * len(breakpoints))
    model_v_lead_values = kwargs.get("model_speed_lead_values", None)
    model_breakpoints = kwargs.get("model_breakpoints", breakpoints)

    # ego state, to be simulated
    n_steps = round(duration / DT_MDL)
    self.t = np.arange(n_steps + 1) * DT_MDL
    self.x_ego = np.zeros_like(self.t)
    self.v_ego = np.zeros_like(self.t)
    self.a_ego = np.zeros_like(self.t)
    self.v_ego[0] = initial_v_ego

    # lead state, known in advance
    # extend so we can populate fake model predicted traj
    lead_t = np.arange(n_steps + LEAD_STEPS[-1] + 1) * DT_MDL
    self.v_lead = np.interp(lead_t, breakpoints, v_lead_values)
    self.a_lead = np.diff(self.v_lead, prepend=self.v_lead[0]) / DT_MDL
    self.x_lead = np.cumsum(np.r_[initial_x_lead, self.v_lead[:-1] * DT_MDL])
    if model_v_lead_values is not None:
      self.model_v_lead = np.interp(lead_t, model_breakpoints, model_v_lead_values)
      self.model_a_lead = np.diff(self.model_v_lead, prepend=self.model_v_lead[0]) / DT_MDL
      self.model_x_lead = np.cumsum(np.r_[initial_x_lead, self.model_v_lead[:-1] * DT_MDL])
    else:
      self.model_v_lead = self.v_lead
      self.model_a_lead = self.a_lead
      self.model_x_lead = self.x_lead
    self.prob_lead = np.zeros_like(self.t) if self.only_radar else np.interp(self.t, breakpoints, prob_lead_values)
    self.lead_present = np.logical_and(self.lead_relevancy, np.logical_or(self.only_radar, self.prob_lead > 0.5))
    self.v_cruise = np.interp(self.t, breakpoints, v_cruise_values)

  def _setup(self, tmp_path):
    ecu = car.CarParams.CarFw.new_message(ecu="hybrid")
    cp = CarInterface.get_params(CAR.TOYOTA_CAMRY_TSS2, gen_empty_fingerprint(), [ecu], False, False, Params(str(tmp_path)), False)
    assert cp.openpilotLongitudinalControl
    self.planner = LongitudinalPlanner(cp, init_v=float(self.v_ego[0]))
    self.track = Track(0, float(self.v_lead[0]), KalmanParams(DT_MDL))
    _, self.sm, self.toggles = planner_fixture()
    self.pm = Publisher()
    self.toggles.model = 'toad-macrostiff'
    self.toggles.speed_limit_controller = True
    self.toggles.vEgoStopping = cp.vEgoStopping
    cs, cc, controls, plan = (self.sm[k] for k in ('carState', 'carControl', 'controlsState', 'frogpilotPlan'))
    cs.gearShifter, cs.canValid = 'drive', True
    cc.longActive = controls.enabled = self.enabled
    controls.longControlState = 'pid' if self.enabled else 'off'
    controls.experimentalMode, controls.forceDecel = False, self.force_decel
    controls.personality = self.personality
    plan.tFollow = long_mpc.get_T_FOLLOW(personality=controls.personality)
    acc, danger, speed = long_mpc.get_jerk_factor(personality=controls.personality)
    plan.accelerationJerk = long_mpc.A_CHANGE_COST * acc
    plan.dangerJerk = long_mpc.DANGER_ZONE_COST * danger
    plan.speedJerk = long_mpc.J_EGO_COST * speed
    plan.minAcceleration, plan.maxAcceleration = -2.4, 1.2
    self.sm['modelV2'].init('leadsV3', len(ModelConstants.LEAD_T_OFFSETS))

  def _make_messages(self, i):
    t = 10_000_000_000 + round(i * DT_MDL * 1e9)
    self.sm.logMonoTime = {'modelV2': t, 'radarState': t - 20_000_000}
    v_ego, v_lead = float(self.v_ego[i]), float(self.v_lead[i])
    cs, model, radar = (self.sm[k] for k in ('carState', 'modelV2', 'radarState'))
    cs.vEgo, cs.aEgo, cs.standstill = v_ego, float(self.a_ego[i]), v_ego < .01
    # Upstream uses 50 m/s for unrestricted cruise. A higher-than-valid MAX
    # triggers the Camry limiter’s fallback to current speed, including zero.
    self.sm["controlsState"].vCruise = min(float(self.v_cruise[i] * 3.6), V_CRUISE_MAX)
    self.sm['frogpilotPlan'].vCruise = float(self.v_cruise[i])
    distance = max(0., float(self.x_lead[i] - self.x_ego[i]))
    prob = float(self.prob_lead[i]) if self.lead_relevancy else 0.
    self.track.update(distance, 0., v_lead - v_ego, v_lead, True)
    lead = self.track.get_RadarState(prob)
    lead['status'] = bool(self.lead_present[i])
    radar.leadTwo = lead
    if not self.only_lead2:
      radar.leadOne = lead

    # The radar tracks the actual lead. Vision can forecast a different future.
    future = i + LEAD_STEPS
    camera_x = self.x_ego[i] - RADAR_TO_CAMERA
    future_x = (self.x_lead[i] + self.model_x_lead[future] - self.model_x_lead[i] - camera_x).tolist()
    future_v = self.model_v_lead[future].tolist()
    future_a = self.model_a_lead[future].tolist()
    for j, model_lead in enumerate(model.leadsV3):
      model_lead.prob = 0.0 if self.only_lead2 and j != 1 else prob
      model_lead.probTime = ModelConstants.LEAD_T_OFFSETS[j]
      model_lead.t = ModelConstants.LEAD_T_IDXS
      model_lead.x, model_lead.v, model_lead.a = future_x, future_v, future_a
    model.velocity.x = [v_ego] * ModelConstants.IDX_N
    model.position.x = (np.asarray(ModelConstants.T_IDXS) * v_ego).tolist()
    model.action.desiredAcceleration = float(self.a_ego[i] + .5)

  def _step(self, i):
    self._make_messages(i)
    self.planner.update(False, self.sm, self.toggles)
    self.planner.publish(False, False, self.sm, self.pm, self.toggles)
    plan = self.pm.plan
    assert self.planner.mpc.solution_status == 0, i
    assert math.isfinite(plan.aTarget) and np.isfinite(self.planner.mpc.x_sol).all(), i
    a = min(-.5, plan.aTarget) if plan.shouldStop else plan.aTarget
    v = max(0., self.v_ego[i] + a * DT_MDL)
    self.v_ego[i + 1] = v
    self.a_ego[i + 1] = a if v > 0. else 0.
    self.x_ego[i + 1] = self.x_ego[i] + v * DT_MDL

  def run(self, tmp_path):
    self._setup(tmp_path)
    for i in range(len(self.t) - 1):
      self._step(i)
    gap = self.x_lead[:len(self.t)] - self.x_ego
    waiting = (self.v_lead[:len(self.t)] > self.v_ego) & (self.a_ego < 1e-3)
    longest = count = 0
    for wait in waiting:
      count = count + 1 if wait else 0
      longest = max(longest, count)
    return Result(float(np.min(gap[self.lead_present], initial=np.inf)), float(self.v_ego[-1]),
                  float(self.a_ego[-1]), max(0, longest - 1) * DT_MDL, float(-self.a_ego.min()))
