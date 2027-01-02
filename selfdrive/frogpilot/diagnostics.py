"""Small, local driving traces with fixed disk and memory budgets."""
import json
import math
import os
from pathlib import Path
import signal
import time
import uuid

# Older installations keep the recorder and model assets in the legacy directory.
ROOT = Path('/data/ragepilot/diagnostics') if Path('/data/ragepilot').is_dir() else Path('/data/toadpilot/diagnostics')
MAX_SEGMENT_BYTES = 2 * 1024 * 1024
MAX_TOTAL_BYTES = 32 * 1024 * 1024
MAX_SEGMENTS = 24
HEALTH_KEY = 'ToadPilotHealth'
VEHICLE_FAULT_ALERTS = frozenset(('canError', 'canBusMissing', 'accFaulted', 'lowSpeedLockout',
                                  'controlsMismatch', 'relayMalfunction', 'usbError'))


def finite(value):
  value = float(value)
  return round(value, 5) if math.isfinite(value) else None


def diagnostic_car_state(sm):
  packet = sm['frogpilotCarState']
  return packet.vehicleState if sm.alive['frogpilotCarState'] and packet._has('vehicleState') else None


def lane_position(model):
  # Positive offset means the model reference point is left of the lane midpoint.
  if len(model.laneLines) < 3 or len(model.laneLineProbs) < 3:
    return None
  left, right = model.laneLines[1], model.laneLines[2]
  if any(not len(line.x) or not len(line.y) or abs(line.x[0]) > 0.01 for line in (left, right)):
    return None
  ly, ry = left.y[0], right.y[0]
  lp, rp = model.laneLineProbs[1], model.laneLineProbs[2]
  if not all(math.isfinite(v) for v in (left.x[0], right.x[0], ly, ry, lp, rp)) or ly >= ry:
    return None
  return dict(left_y_m=finite(ly), right_y_m=finite(ry), left_prob=finite(lp), right_prob=finite(rp),
              left_of_center_m=finite((ly + ry) / 2), lane_change=str(model.meta.laneChangeState))


def lane_change_evidence(sm, now):
  """Keep the model's maneuver estimate separate from its path and the measured steering."""
  model = sm['modelV2']
  meta = model.meta
  state = str(meta.laneChangeState)
  if state == 'off':
    return None
  stamp = sm.logMonoTime.get('modelV2', 0)
  if not (sm.alive.get('modelV2') and sm.valid.get('modelV2') and stamp > 0 and 0 <= now - stamp * 1e-9 <= .15):
    return None

  from cereal import log
  from openpilot.selfdrive.toad_modeld.single_line_clearance import samples
  data = dict(frame=model.frameId, model_ns=stamp, state=state, direction=str(meta.laneChangeDirection),
              turn=str(meta.turnDirection))
  probs = meta.desireState
  if len(probs) > log.Desire.laneChangeRight:
    left, right = probs[log.Desire.laneChangeLeft], probs[log.Desire.laneChangeRight]
    if 0 <= left <= 1 and 0 <= right <= 1 and left + right <= 1.00001:
      # DesireHelper compares the unrounded sum with .02 after its fade.
      data.update(left_prob=finite(left), right_prob=finite(right), below_finish_threshold=left + right < .02)

  prediction = meta.desirePrediction
  if len(prediction) == 32:
    data['predicted_left'] = [finite(prediction[i + log.Desire.laneChangeLeft]) for i in range(0, 32, 8)]
    data['predicted_right'] = [finite(prediction[i + log.Desire.laneChangeRight]) for i in range(0, 32, 8)]

  # Both inner lines can be reassigned during a crossing. Retain all four
  # in model coordinates (right positive), even when confidence falls.
  distances = (0., 10., 20., 30., 40.)
  data['x_m'] = distances
  data['line_prob'] = [finite(p) for p in list(model.laneLineProbs)[:4]]
  data['line_std_m'] = [finite(s) for s in list(model.laneLineStds)[:4]]

  def profile(line, stations):
    try:
      return [finite(y) for y in samples(line, stations)]
    except ValueError:
      return None

  data['line_y_m'] = [profile(line, distances) for line in list(model.laneLines)[:4]]
  # A short plan still has useful near-field samples. Never extrapolate it.
  position = model.position
  if len(position.x):
    covered = [x for x in distances[1:] if x <= position.x[-1]]
    if covered:
      data['path_y_m'] = profile(position, covered)
      data['path_x_m'] = covered

  # Preserve the near-term plan independently of the action output. The
  # recorded timestamps allow interpolation at different steering delays.
  yaw = model.orientation
  if len(model.orientationRate.z) and len(yaw.t) == len(yaw.z) and len(yaw.t):
    data['yaw_rate_rad_s'] = finite(model.orientationRate.z[0])
    data['yaw_plan'] = [[finite(t), finite(z)] for t, z in zip(yaw.t, yaw.z) if 0 <= t <= 1.]
  return data


def line_clearance_evidence(model, speed, floor):
  """Sample the same four stations as check_boundary, even on rejected frames."""
  from openpilot.selfdrive.toad_modeld.single_line_clearance import EDGE_RESERVE_M, EDGE_STD_MULTIPLIER, samples
  try:
    lp, rp = model.laneLineProbs[1], model.laneLineProbs[2]
    if not (5. <= speed <= 35. and 0. <= min(lp, rp) <= .5 and floor <= max(lp, rp) <= 1.):
      return None
    side, sign = (1, 1) if lp > rp else (2, -1)
    ds = (0., 5., 10., max(12., min(30., speed * .8)))
    path = [0.] + samples(model.position, ds[1:])
    def distances(line):
      return [finite(sign * (y + .04 - p)) for y, p in zip(samples(line, ds), path)]
    far_std = model.roadEdgeStds[2-side]
    if not all(math.isfinite(x) and x >= 0. for x in (far_std, model.laneLineStds[side])):
      return None
    far = distances(model.roadEdges[2-side])
    return dict(side='left' if sign == 1 else 'right', lookahead_m=finite(ds[-1]),
                gap_m=[-x for x in distances(model.laneLines[side])], opposite_m=distances(model.laneLines[3-side]),
                far_room_m=[finite(x - EDGE_RESERVE_M - EDGE_STD_MULTIPLIER * far_std) for x in far],
                line_std_m=finite(model.laneLineStds[side]), far_std_m=finite(far_std))
  except (AttributeError, IndexError, TypeError, ValueError, OverflowError):
    return None


def path_evidence(sm, now, speed, confidence_pct=90):
  """Recompute geometry only. Never treat this 5 Hz snapshot as a control decision."""
  from openpilot.selfdrive.toad_modeld.path_recovery import confidence_percent, lane_geometry
  floor = confidence_percent(confidence_pct) / 100.

  stamp = sm.logMonoTime.get('modelV2', 0) * 1e-9
  if not (stamp > 0 and 0 <= now - stamp <= .2 and sm.alive['modelV2'] and sm.valid['modelV2']):
    return None
  model = sm['modelV2']
  if len(model.laneLineProbs) < 3:
    return None
  if not all(floor <= model.laneLineProbs[i] <= 1. for i in (1, 2)):
    evidence = line_clearance_evidence(model, speed, floor)
    return dict(geometry='weak_lines', clearance=evidence) if evidence else dict(geometry='weak_lines')
  geometry = lane_geometry(model, speed, confidence_floor=floor)
  if not geometry.valid:
    return dict(geometry='rejected')
  return dict(geometry='valid', left_of_center_m=finite(geometry.lane_offset),
              path_left_of_center_m=finite(-geometry.path_bias), lookahead_m=finite(max(12., min(30., speed * .8))))


def heading_evidence(sm, now, speed):
  """Keep the forecast's starting angle separate from yaw and lane position."""
  def fresh(service):
    stamp = sm.logMonoTime.get(service, 0) * 1e-9
    return (stamp > 0. and 0. <= now-stamp <= .15 and sm.valid.get(service) and sm.alive.get(service))

  if not (2. <= speed <= 35. and fresh('modelV2')):
    return None
  model = sm['modelV2']
  pos = model.position
  if min(len(pos.x), len(pos.y)) < 2:
    return None
  dx, dy = pos.x[1]-pos.x[0], pos.y[1]-pos.y[0]
  if not (dx > .001 and math.isfinite(dx) and math.isfinite(dy)):
    return None
  data = dict(frame=model.frameId, model_ns=sm.logMonoTime['modelV2'],
              path_angle_rad=finite(math.atan2(dy, dx)))
  if len(model.velocity.x) and len(model.velocity.y):
    data.update(model_vx=finite(model.velocity.x[0]), model_vy=finite(model.velocity.y[0]))
  if len(model.orientationRate.z):
    data['model_yaw_rate'] = finite(model.orientationRate.z[0])
  if len(model.orientation.z) > 9 and len(model.orientation.t) > 9:
    data.update(model_yaw_rad=finite(model.orientation.z[9]), horizon_s=finite(model.orientation.t[9]))
  if fresh('liveLocationKalman'):
    loc = sm['liveLocationKalman']
    if loc.inputsOK and loc.sensorsOK and loc.posenetOK and loc.deviceStable:
      for name, vector, index in (('yaw_rate', loc.angularVelocityCalibrated, 2),
                                  ('vy', loc.velocityCalibrated, 1)):
        if vector.valid and min(len(vector.value), len(vector.std)) > index:
          value, std = vector.value[index], vector.std[index]
          if math.isfinite(value) and math.isfinite(std) and std >= 0.:
            data[name] = finite(value)
            data[name + '_std'] = finite(std)
            data['location_ns'] = sm.logMonoTime['liveLocationKalman']
  return data


def torque_evidence(sm, now):
  """Sample one active PID calculation. The returned command has its own clock."""
  def recent(service):
    stamp = sm.logMonoTime.get(service, 0)
    if stamp > 0 and sm.valid.get(service) and sm.alive.get(service) and 0. <= now - stamp * 1e-9 <= .03:
      return stamp
    return None

  stamp = recent('controlsState')
  if stamp is None:
    return None
  controls = sm['controlsState']
  state = controls.lateralControlState
  if state.which() != 'torqueState' or not state.torqueState.active:
    return None
  pid = state.torqueState
  # Keep the controller's native units. Output includes pacing and driver
  # override, while P/I/D/F describe the calculation before those steps.
  terms = dict(p=pid.p, i=pid.i, d=pid.d, f=pid.f, output=pid.output,
               desired_mps2=pid.desiredLateralAccel, wheel_mps2=pid.actualLateralAccel)
  if not all(map(math.isfinite, terms.values())):
    return None
  result = dict(controls_ns=stamp, model_ns=controls.lateralPlanMonoTime, saturated=pid.saturated,
                **{k: finite(v) for k, v in terms.items()})
  output_stamp = recent('carOutput')
  if output_stamp is not None:
    out = sm['carOutput'].actuatorsOutput
    target, returned = out.toadPilotHighTorqueTargetCan, out.steerOutputCan
    if math.isfinite(target) and math.isfinite(returned):
      result.update(output_ns=output_stamp, target_can=target, returned_can=returned,
                    steer_request=out.toadPilotSteerRequest)
  return result


def recovery_snapshot(params_memory, now):
  # Steering status is a slower heartbeat. Preserve its age separately.
  try:
    status = json.loads(params_memory.get('ToadPilotSteeringStatus') or b'{}')
    age = now - status['published_at_unix']
    if 0 <= age <= 1.2:
      return dict(age_s=round(age, 3), state=status['path_recovery_state'],
                  version=status.get('path_recovery_version'), mode=status.get('centering_mode'),
                  lat_accel=status.get('centering_lat_accel'), stored_lat_accel=status.get('centering_stored_lat_accel'),
                  filtered_offset_m=status.get('centering_filtered_offset_m'), at_limit=status.get('centering_at_limit'),
                  reference=status.get('centering_reference'), midpoint_ticks=status.get('midpoint_ticks'),
                  lane_reference={k[15:]: v for k, v in status.items() if k.startswith('lane_reference_')},
                  responses=status.get('centering_responses', []),
                  last_reset=status.get('centering_last_reset'), last_run=status.get('centering_last_run'),
                  midpoint_check=status.get('centering_midpoint_check'), last_midpoint_loss=status.get('centering_last_midpoint_loss'),
                  run_ticks=status.get('centering_run_ticks'), approach_ticks=status.get('centering_approach_ticks'),
                  gate=status.get('path_recovery_gate'), early_frames=status.get('centering_evidence_frames'),
                  confirmed=status['path_recovery_confirmed'], trim=status['path_recovery_curvature_delta'],
                  condition=status.get('centering_condition'), gap_m=status.get('visible_line_gap_m'),
                  center_to_line_target_m=status.get('visible_line_target_m'),
                  confidence_pct=status.get('lane_confidence_pct', 90),
                  line_return=status.get('line_return'),
                  line_check=status.get('visible_line_check'), one_line_ticks=status.get('one_line_request_ticks'),
                  two_line_ticks=status.get('two_line_request_ticks'), strong_early_ticks=status.get('strong_lane_early_ticks'),
                  retained_ticks=status.get('retained_lane_ticks'), outside_ticks=status.get('outside_bend_ticks'),
                  outside_margin=status.get('outside_bend_margin'),
                  persistent_ticks=status.get('persistent_lane_ticks'), persistent_frames=status.get('persistent_lane_frames'),
                  city_bend_ticks=status.get('midpoint_city_bend_ticks'),
                  slow_release_ticks=status.get('midpoint_slow_release_ticks'),
                  junction_clear_s=status.get('centering_junction_remaining_s'),
                  wide_prompt_only=status.get('wide_lane_prompt_only'),
                  wide_end=status.get('wide_lane_last_end'), wide_blocked_by=status.get('wide_lane_blocked_by'),
                  wide_frames=status.get('wide_lane_frames'), wide_baseline_m=status.get('wide_lane_baseline_m'),
                  wide_baseline_frames=status.get('wide_lane_baseline_frames'),
                  wide_baseline_cleared_mono=status.get('wide_lane_baseline_cleared_mono'),
                  wide_baseline_age_s=status.get('wide_lane_baseline_age_s'),
                  wide_min_width_m=status.get('wide_lane_min_width_m'), wide_max_width_m=status.get('wide_lane_max_width_m'),
                  wide_side=status.get('wide_lane_side'), wide_cue=status.get('wide_lane_cue'),
                  paired=status.get('centering_paired'), strong_frames=status.get('strong_lane_frames'),
                  wide_source=status.get('wide_lane_source'), wide_opening=status.get('wide_lane_opening'),
                  wide_target_left_m=status.get('wide_lane_target_left_m'), wide_min_gap_m=status.get('wide_lane_min_gap_m'),
                  wide_ticks=status.get('wide_lane_request_ticks'))
  except (ValueError, KeyError, TypeError, OSError):
    pass
  return None


def radar_leads(sm, now, speed=None):
  radar_time = sm.logMonoTime.get('radarState', 0) * 1e-9
  if not (sm.alive.get('radarState') and sm.valid['radarState'] and radar_time > 0 and 0 <= now - radar_time <= .2):
    return None
  radar = sm['radarState']
  return [dict(slot=slot, model_ns=radar.mdMonoTime, track=lead.radarTrackId, radar=lead.radar, gap=finite(lead.dRel),
               time_gap_s=(finite(lead.dRel / speed) if lead.radar and speed is not None and
                           math.isfinite(speed) and speed > 1. and lead.dRel > 0. else None),
               lateral=finite(lead.yRel), relative_speed=finite(lead.vRel), speed=finite(lead.vLead), accel=finite(lead.aLeadK),
               tau=finite(lead.aLeadTau), probability=finite(lead.modelProb))
          for slot, lead in enumerate((radar.leadOne, radar.leadTwo)) if lead.status]


def vision_leads(sm, now):
  """Keep the model's unassociated lead hypotheses beside the fused output."""
  stamp = sm.logMonoTime.get('modelV2', 0) * 1e-9
  if not (stamp > 0 and 0 <= now - stamp <= .2 and sm.alive['modelV2'] and sm.valid['modelV2']):
    return None
  model = sm['modelV2']
  results = []
  for slot, lead in enumerate(model.leadsV3):
    if slot >= 2:
      break
    if lead.prob >= .2 and len(lead.x) and len(lead.y) and len(lead.v) and len(model.velocity.x):
      results.append(dict(slot=slot, frame=model.frameId, model_ns=sm.logMonoTime['modelV2'],
                          probability=finite(lead.prob), camera_x=finite(lead.x[0]),
                          camera_y=finite(lead.y[0]), relative_speed=finite(lead.v[0] - model.velocity.x[0])))
  return results


def user_flag_time(sm, now):
  # The sidebar publishes a single event. Keep its original clock so the
  # nearest preceding and following samples can both be located.
  if sm.updated.get('userFlag') and sm.valid.get('userFlag'):
    stamp = sm.logMonoTime.get('userFlag', 0)
    if stamp > 0 and 0. <= now - stamp * 1e-9 <= .5:
      return stamp
  return None


def steering_comparison(model):
  """Record the two independent outputs before lane selection, including short takeoff plans."""
  if not hasattr(model, '_has') or not model._has('steeringPreview'):
    return None
  direct, path = model.steeringPreview.curvature, model.action.desiredCurvature
  if math.isfinite(direct) and math.isfinite(path):
    return dict(frame=model.frameId, path=round(path, 8), direct=round(direct, 8))
  return None


def driving_sample(sm, now, cs=None, confidence_pct=90):
  if cs is None:
    cs = sm['carState']
  cc, output = sm['carControl'], sm['carOutput'].actuatorsOutput
  controls, plan, model = sm['controlsState'], sm['longitudinalPlan'], sm['modelV2']
  fp_plan = sm['frogpilotPlan'] if sm.alive['frogpilotPlan'] and sm.valid['frogpilotPlan'] else None
  sample = dict(t=round(time.time(), 3), mono=round(now, 3), speed=finite(cs.vEgo),
    heading=heading_evidence(sm, now, cs.vEgo) if cc.latActive else None,
    torque=torque_evidence(sm, now) if cs.canValid and cc.latActive else None,
    lane=lane_position(model), path_evidence=path_evidence(sm, now, cs.vEgo, confidence_pct),
    left_blinker=bool(cs.leftBlinker), right_blinker=bool(cs.rightBlinker),
    standstill=bool(cs.standstill), wheel_speed_mps=finite(cs.vEgoRaw),
    accel=finite(cs.aEgo), steering_pressed=bool(cs.steeringPressed), brake_pressed=bool(cs.brakePressed),
    steering_angle_deg=finite(cs.steeringAngleDeg), driver_torque=finite(cs.steeringTorque),
    motor_torque=finite(getattr(cs, 'steeringTorqueEps', math.nan)),
    requested_curvature=finite(controls.desiredCurvature),
    measured_curvature=finite(controls.curvature), long_control_state=str(controls.longControlState),
    enabled=bool(controls.enabled), lat_active=bool(cc.latActive), long_active=bool(cc.longActive),
    requested_steer=finite(cc.actuators.steer), output_steer=finite(output.steer),
    requested_accel=finite(cc.actuators.accel), output_accel=finite(output.accel),
    planner_accel=finite(plan.accels[0]) if len(plan.accels) else None,
    planner_source=str(plan.longitudinalPlanSource), gas_pressed=bool(cs.gasPressed),
    radar_leads=radar_leads(sm, now, cs.vEgo if cs.canValid else None), vision_leads=vision_leads(sm, now),
    left_blindspot=bool(cs.leftBlindspot), right_blindspot=bool(cs.rightBlindspot),
    traffic_blend=finite(fp_plan.trafficModeBlend) if fp_plan is not None else None,
    personality=str(controls.personality),
    # FrogPilot publishes the whole-metre reference before MPC adjustments.
    # Equal follow times can belong to profiles with different jerk weights.
    base_follow_m=int(fp_plan.desiredFollowDistance) if fp_plan is not None else None,
    accel_limit=finite(fp_plan.maxAcceleration) if fp_plan is not None else None,
    follow_time=finite(fp_plan.tFollow) if fp_plan is not None else None,
    should_stop=bool(plan.shouldStop),
    planner_target=finite(plan.aTarget), experimental_mode=bool(controls.experimentalMode),
    model_accel=finite(model.action.desiredAcceleration), model_stop=bool(model.action.shouldStop),
    model_curvature=finite(model.action.desiredCurvature),
    model_length=finite(model.position.x[-1]) if len(model.position.x) else None,
    stop_detected=bool(fp_plan.redLight) if fp_plan is not None else None,
    approach_stop_length=finite(fp_plan.approachStopLength) if fp_plan is not None else None,
    forced_stop=bool(fp_plan.forcingStop) if fp_plan is not None else None,
    map_stop_active=bool(fp_plan.mapStopActive) if fp_plan is not None else None,
    map_stop_state=str(fp_plan.mapStopState) if fp_plan is not None else None,
    map_stop_distance_m=finite(fp_plan.mapStopDistance) if fp_plan is not None and fp_plan.mapStopActive else None,
    map_turn_speed_mps=finite(fp_plan.mtscSpeed) if fp_plan is not None else None,
    vision_turn_speed_mps=finite(fp_plan.vtscSpeed) if fp_plan is not None else None,
    cruise_limit_mps=finite(controls.vCruise / 3.6),
    planned_cruise_speed_mps=finite(fp_plan.vCruise) if fp_plan is not None else None,
    traffic_mode=bool(sm['frogpilotCarState'].trafficMode) if sm.alive['frogpilotCarState'] and sm.valid['frogpilotCarState'] else None,
    model_ms=finite(model.modelExecutionTime * 1000), frame_drop_percent=finite(model.frameDropPerc))
  change = lane_change_evidence(sm, now)
  if change is not None:
    sample['lane_change'] = change
  return sample


def vehicle_fault_sample(sm, now, cs=None):
  controls = sm['controlsState']
  car = None
  if cs is None and sm.alive.get('carState', False):
    cs = sm['carState']
  if cs is not None:
    car = dict(can_valid=cs.canValid, can_timeout=cs.canTimeout, can_error_counter=cs.canErrorCounter,
               acc_faulted=cs.accFaulted, temporary_acc_fault=cs.carFaultedNonCritical)

  pandas = None
  if sm.alive['pandaStates'] and sm.valid['pandaStates']:
    pandas = []
    for p in sm['pandaStates']:
      buses = [dict(bus_off=bus.busOff, bus_off_count=bus.busOffCnt, errors=bus.totalErrorCnt,
                    last_error=str(bus.lastStoredError), rx_lost=bus.totalRxLostCnt, tx_lost=bus.totalTxLostCnt)
               for bus in (p.canState0, p.canState1, p.canState2)]
      pandas.append(dict(faults=[str(fault) for fault in p.faults], heartbeat_lost=p.heartbeatLost,
                         safety_rx_invalid=p.safetyRxInvalid, safety_rx_checks_invalid=p.safetyRxChecksInvalid,
                         safety_tx_blocked=p.safetyTxBlocked, rx_overflow=p.rxBufferOverflow, voltage_mv=p.voltage,
                         can_buses=buses))

  return dict(t=round(time.time(), 3), mono=round(now, 3), alert_type=controls.alertType,
              alert_text_1=controls.alertText1, alert_text_2=controls.alertText2, car=car, pandas=pandas)


class Recorder:
  def __init__(self, root=ROOT, segment_limit=MAX_SEGMENT_BYTES, total_limit=MAX_TOTAL_BYTES, max_segments=MAX_SEGMENTS):
    self.root = Path(root)
    self.root.mkdir(parents=True, exist_ok=True)
    self.segment_limit, self.total_limit, self.max_segments = segment_limit, total_limit, max_segments
    self.file = None
    self.session = None
    self.index = 0
    self.bytes = 0
    self.summary = {}
    self.previous_override = False
    self.error = None
    self.prune()

  def prune(self, reserve=0):
    # The device clock may be unset when the drive starts and correct itself before rotation.
    traces = sorted(self.root.glob('*.jsonl'), key=lambda p: p.stat().st_mtime_ns)
    sizes = {p: p.stat().st_size + (p.with_suffix('.json').stat().st_size if p.with_suffix('.json').exists() else 0)
             for p in traces}
    total = sum(sizes.values())
    while traces and (len(traces) > self.max_segments or total + reserve > self.total_limit):
      path = traces.pop(0)
      if self.file and path == self.path:
        continue
      total -= sizes[path]
      path.unlink(missing_ok=True)
      path.with_suffix('.json').unlink(missing_ok=True)

  def start(self, model):
    self.session = time.strftime('%Y%m%dT%H%M%SZ', time.gmtime()) + '-' + uuid.uuid4().hex[:8]
    self.index = 0
    self.model = model
    self._open()

  def _open(self):
    self.index += 1
    name = f'{self.session}-{self.index:03d}.jsonl'
    self.path = self.root / name
    fd = os.open(self.path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    self.file = os.fdopen(fd, 'wb', buffering=16384)
    self.bytes = 0
    self.previous_override = False
    self.summary = dict(id=Path(name).stem, session=self.session, model=self.model, started_at=time.time(),
                        samples=0, override_events=0, requested_saturation_samples=0,
                        peak_model_ms=0., peak_frame_drop_percent=0., max_command_gap=0., complete=False)
    self._write({'type': 'header', 'schema_version': 1, 'sample_hz': 5, **self.summary})
    self.prune(reserve=self.segment_limit + 16384)

  def _write(self, value):
    data = (json.dumps(value, separators=(',', ':'), allow_nan=False) + '\n').encode()
    self.file.write(data)
    self.bytes += len(data)

  def _rotate_if_full(self):
    if self.bytes >= self.segment_limit:
      self.close('segment_limit')
      self._open()

  def fault(self, value):
    self._rotate_if_full()
    self._write({'type': 'vehicle_fault', **value})
    self.file.flush()

  def sample(self, value):
    self._rotate_if_full()
    self._write({'type': 'sample', **value})
    s = self.summary
    s['samples'] += 1
    override = bool(value.get('steering_pressed'))
    s['override_events'] += int(override and not self.previous_override)
    self.previous_override = override
    s['requested_saturation_samples'] += int(abs(value.get('requested_steer') or 0.) >= .98)
    s['peak_model_ms'] = max(s['peak_model_ms'], value.get('model_ms') or 0.)
    s['peak_frame_drop_percent'] = max(s['peak_frame_drop_percent'], value.get('frame_drop_percent') or 0.)
    s['max_command_gap'] = max(s['max_command_gap'], abs((value.get('requested_steer') or 0.) - (value.get('output_steer') or 0.)))
    if s['samples'] % 10 == 0:
      self.file.flush()

  def close(self, reason='offroad'):
    if self.file:
      self.summary.update(completed_at=time.time(), complete=True, end_reason=reason)
      self._write({'type': 'summary', **self.summary})
      path = self.path.with_suffix('.json')
      self.file.close()
      self.file = None
      temp = path.with_suffix('.tmp')
      temp.write_text(json.dumps(self.summary, allow_nan=False))
      temp.chmod(0o600)
      temp.replace(path)
      self.prune()


def list_trips(root=ROOT):
  result = []
  for path in sorted(Path(root).glob('*.json'), reverse=True)[:MAX_SEGMENTS]:
    try:
      if path.stat().st_size <= 16384:
        result.append(json.loads(path.read_text()))
    except (OSError, ValueError):
      continue
  return result


def read_trip(trace_id, root=ROOT):
  import re
  if not re.fullmatch(r'\d{8}T\d{6}Z-[a-f0-9]{8}-\d{3,6}', trace_id):
    raise ValueError('Unknown trip.')
  path = Path(root) / (trace_id + '.jsonl')
  if not path.is_file() or path.is_symlink() or path.stat().st_size > MAX_SEGMENT_BYTES + 32768:
    raise ValueError('Unknown trip.')
  # One bounded segment, downsampled for the browser; downloads retain all samples.
  samples = []
  with path.open() as stream:
    for line in stream:
      try:
        record = json.loads(line)
        if record.get('type') == 'sample':
          samples.append(record)
      except ValueError:
        continue
  step = max(1, math.ceil(len(samples) / 1000))
  return dict(id=trace_id, samples=samples[::step])


def road_geometry(model, calibration=None):
  """Send sparse forward/right coordinates to the browser, never to the trace."""
  def points(line):
    xs, ys, zs = line.x, line.y, line.z
    count = min(len(xs), len(ys), 33)
    result = []
    for i in range(0, count, 2):
      x, y = xs[i], ys[i]
      if not math.isfinite(x) or not math.isfinite(y) or abs(y) > 50 or x > 110:
        break
      if x < -1 or (result and x <= result[-1][0]):
        break
      z = zs[i] if i < len(zs) else None
      result.append([round(x, 2), round(y, 3), round(z, 3) if z is not None and math.isfinite(z) else None])
    return result if len(result) >= 3 else []

  lanes = model.laneLines
  pose = None
  if calibration is not None and str(calibration.calStatus) == 'calibrated':
    angles, height = list(calibration.rpyCalib), list(calibration.height)
    if len(angles) == 3 and height and .4 < height[0] < 3 and all(abs(a) < .6 for a in angles):
      pose = [round(v, 6) for v in angles + height[:1]]
  def feature(line, probability):
    return dict(points=points(line), strength=round(max(0., min(1., probability)), 3)) if math.isfinite(probability) else None

  probs = getattr(model, 'laneLineProbs', ())
  outer = [feature(lanes[i], probs[i]) for i in (0, 3)] if min(len(lanes), len(probs)) >= 4 else []
  edges = [feature(line, 1. - std) for line, std in zip(getattr(model, 'roadEdges', ()), getattr(model, 'roadEdgeStds', ()))]
  preview = getattr(model, 'steeringPreview', None)
  point = None
  if preview is not None and preview.x > 0 and all(map(math.isfinite, (preview.x, preview.y, preview.z))):
    point = [preview.x, preview.y, preview.z]
  return dict(pose=pose, steering_preview=point, outer=outer, edges=edges, lines=[points(lanes[i]) for i in (1, 2)] if len(lanes) >= 3 else [[], []],
              path=points(model.position), frame=model.frameId)


def cockpit_steering(recovery, lateral):
  recovery = recovery or {}
  age = recovery.get('age_s')
  fresh = type(age) in (int, float) and 0 <= age < .5
  lane = recovery.get('lane_reference') or {}
  reference = recovery.get('reference')
  apex = fresh and lateral is True and recovery.get('mode') == 'apex'
  # Apex steers from both markings or from one. Name the one it follows.
  apex_active = (apex and reference in ('midpoint', 'single', 'widening')
                 and recovery.get('confirmed') is True and lane.get('active') is True)
  # Only claim the model when Apex reports it is neither tracking nor holding.
  model = (apex and not lane.get('active') and not lane.get('holding')
           and (reference == 'model' or lane.get('active') is False))
  # The side outlives a return to both markings, so ignore it there.
  side = lane.get('side') if apex_active and reference != 'midpoint' else None
  weight = lane.get('weight')
  return dict(mode=recovery.get('mode') if fresh else None, apex_active=apex_active,
              apex_age_s=age if apex_active else None,
              apex_weight=weight if apex_active and type(weight) in (float, int) and 0 <= weight <= 1 else None,
              apex_side=side if side in ('left', 'right') else None,
              steering_source='apex' if apex_active else 'model' if model else None,
              lane_reason=lane.get('reason') if fresh else None)


def cockpit_snapshot(sample, model=None, calibration=None):
  """Reuse validated recorder values without opening additional messaging readers."""
  lead = next((item for item in sample.get('radar_leads') or [] if item['slot'] == 0), {})
  recovery = sample.get('recovery') or {}
  lane = sample.get('lane') or {}
  cruise = sample.get('cruise_limit_mps')
  geometry = sample.get('path_evidence') or {}
  return dict(speed=sample.get('speed'), angle=sample.get('steering_angle_deg'), accel=sample.get('accel'),
              cruise=cruise if cruise is not None and 0 < cruise <= 145 / 3.6 + .001 else None,
              lateral=sample.get('lat_active'), longitudinal=sample.get('long_active'),
              left=lane.get('left_prob'), right=lane.get('right_prob'),
              offset=lane.get('left_of_center_m') if geometry.get('geometry') == 'valid' and lane.get('lane_change') == 'off' else None,
              road=road_geometry(model, calibration) if model is not None else None,
              lane_change=str(getattr(getattr(model, 'meta', None), 'laneChangeState', 'off')),
              lane_direction=str(getattr(getattr(model, 'meta', None), 'laneChangeDirection', 'none')),
              blinkers=[sample.get('left_blinker'), sample.get('right_blinker')],
              blindspots=[sample.get('left_blindspot'), sample.get('right_blindspot')],
              lead_right=-lead['lateral'] if lead.get('lateral') is not None else None,
              relative_speed=lead.get('relative_speed'), lead_track=lead.get('track'), gap=lead.get('gap'),
              lane_floor=(recovery.get('confidence_pct') or 90) / 100 if recovery else None,
              **cockpit_steering(recovery, sample.get('lat_active')))


def live_cockpit(sm, now, cs, sample=None):
  """A display never depends on trace recording or the health of unrelated planners."""
  def fresh(name, age=.25):
    return sm.alive[name] and sm.valid[name] and 0 <= now - sm.logMonoTime[name] * 1e-9 <= age

  car_ok = cs is not None and cs.canValid and fresh('frogpilotCarState')
  model = sm['modelV2'] if fresh('modelV2') else None
  if not car_ok and model is None:
    return None
  calibration = sm['liveCalibration'] if fresh('liveCalibration', 1.) else None
  data = dict(radar_leads=radar_leads(sm, now))
  if model is not None:
    data['lane'] = lane_position(model)
  if car_ok:
    data.update(speed=finite(cs.vEgo), steering_angle_deg=finite(cs.steeringAngleDeg), accel=finite(cs.aEgo))
    if model is not None:
      data['path_evidence'] = sample.get('path_evidence') if sample and 'path_evidence' in sample else path_evidence(sm, now, cs.vEgo)
    if fresh('controlsState'):
      data['cruise_limit_mps'] = finite(sm['controlsState'].vCruise / 3.6)
    if fresh('carControl'):
      cc = sm['carControl']
      data.update(lat_active=cc.latActive, long_active=cc.longActive, recovery=(sample or {}).get('recovery'))

  result = cockpit_snapshot(data, model, calibration)
  if car_ok and fresh('controlsState'):
    result['experimental'] = bool(sm['controlsState'].experimentalMode)
  if fresh('liveLocationKalman'):
    result['gps_ok'] = bool(sm['liveLocationKalman'].gpsOK)
  if data.get('lane'):
    result['lane_change'] = data['lane']['lane_change']
  if car_ok:
    sign = finite(sm['frogpilotCarState'].dashboardSpeedLimit)
    result.update(limit=sign if sign is not None and 0 < sign <= 55 else None,
                  brake_pressed=bool(getattr(cs, 'brakePressed', False)),
                  blinkers=[cs.leftBlinker, cs.rightBlinker], blindspots=[cs.leftBlindspot, cs.rightBlindspot])
  return result


def screen_style():
  from openpilot.selfdrive.frogpilot.frogpilot_variables import get_frogpilot_toggles
  toggles = get_frogpilot_toggles(block=False)
  style = 'rage' if getattr(toggles, 'rage_road', False) else 'rainbow' if getattr(toggles, 'rainbow_path', False) else 'classic'
  width = getattr(toggles, 'path_width', .9) if getattr(toggles, 'model_ui', False) else .9
  return dict(path=style, width=round(max(.2, min(1.5, width)), 3))


def screenless_stats():
  # hardwared is intentionally absent. Report OS counters only in the cockpit.
  import psutil
  from openpilot.system.hardware import HARDWARE
  from openpilot.system.hardware.hardwared import read_tz
  from openpilot.system.loggerd.config import get_available_percent

  zones, scale = HARDWARE.get_thermal_config().cpu
  temperatures = []
  for zone in zones:
    try:
      if value := read_tz(zone):
        temperatures.append(value / scale)
    except (KeyError, OSError, ValueError):
      continue
  return dict(max_cpu_temp_c=max(temperatures, default=None), memory_percent=psutil.virtual_memory().percent,
              cpu_percent=psutil.cpu_percent(percpu=True), free_space_percent=get_available_percent())


def main():
  from openpilot.selfdrive.frogpilot.surroundings import Surroundings
  from cereal import messaging
  from openpilot.common.params import Params
  from openpilot.selfdrive.frogpilot.navigation.junctions import Junctions, position
  from openpilot.selfdrive.frogpilot.frogpilot_variables import params_memory
  from openpilot.selfdrive.frogpilot.ragepilot import read_ragepilot_config
  from openpilot.selfdrive.frogpilot.model_reboot import disengagement_snapshot
  from openpilot.system.loggerd.config import get_available_bytes
  sm = messaging.SubMaster(['deviceState', 'carControl', 'carOutput', 'controlsState',
                            'modelV2', 'longitudinalPlan', 'frogpilotPlan', 'frogpilotCarState', 'pandaStates', 'radarState', 'liveTracks',
                            'navInstruction', 'frogpilotNavigation', 'liveLocationKalman', 'userFlag', 'liveCalibration'], frequency=5)
  surroundings = Surroundings()
  junctions = Junctions()
  junction = None
  shadow = None
  if os.getenv('RAGEPILOT_SHADOW') == '1':
    from openpilot.selfdrive.frogpilot.centering_shadow import ShadowWindow
    shadow = ShadowWindow(messaging.SubMaster(['modelV2', 'carControl', 'carOutput', 'frogpilotCarState', 'navInstruction'], poll='modelV2'))
  window = None
  params = Params()
  screenless = os.getenv("RAGEPILOT_SCREENLESS_STATS") == "1"
  from openpilot.selfdrive.frogpilot.navigation import display_route
  from openpilot.selfdrive.frogpilot.navigation.streets import features, SignalMotion
  from openpilot.selfdrive.frogpilot.navigation.junctions import fresh
  motion = SignalMotion()
  guide = display_route.Guide(params) if os.getenv('RAGEPILOT_DISPLAY_ROUTE') == '1' else None
  recorder = Recorder()
  stopped = False

  def stop(*_):
    nonlocal stopped
    stopped = True

  signal.signal(signal.SIGTERM, stop)
  signal.signal(signal.SIGINT, stop)
  tick = 0
  recording_enabled = True
  previous_fault = ''
  health = {}
  try:
    while not stopped:
      start = time.monotonic()
      sm.update(0)
      onroad = bool(sm.alive['deviceState'] and sm.valid['deviceState'] and sm['deviceState'].started)
      required = ['frogpilotCarState', 'carControl', 'carOutput', 'controlsState', 'modelV2', 'longitudinalPlan']
      cs = diagnostic_car_state(sm)
      healthy = sm.all_checks(required) and cs is not None
      if tick % 5 == 0 or not onroad or not health.get("onroad"):
        recording_enabled = read_ragepilot_config(params).telemetry
      error = None
      sample = None
      now = time.monotonic()
      junction_inputs_valid = (onroad and healthy and 0 <= now-sm.logMonoTime['frogpilotCarState']*1e-9 <= .25 and
                               cs.canValid and not cs.standstill and 5. <= cs.vEgo <= 45. and position(sm, now) is not None)
      if not junction_inputs_valid:
        junctions.reset_fork()
        junction = None
      elif tick % 5 == 0:
        junction = junctions.update(sm, cs, now)
      try:
        if onroad and recording_enabled and not recorder.file:
          recorder.start(params.get('Model', encoding='utf-8') or 'unknown')
        elif not onroad or not recording_enabled:
          recorder.close('offroad' if not onroad else 'disabled')
        if onroad and recording_enabled and healthy:
          recovery = recovery_snapshot(params_memory, time.time())
          sample = driving_sample(sm, time.monotonic(), cs, (recovery or {}).get('confidence_pct', 90))
          flag_time = user_flag_time(sm, time.monotonic())
          if flag_time is not None:
            sample['user_flag_ns'] = flag_time
          sample['junction'] = junction
          sample['offline_fork'] = junctions.status()
          sample['recovery'] = recovery
          if window is not None and 0 <= start - window['end_mono'] <= .15:
            sample['centering_shadow'] = window
          recorder.sample(sample)
        if recorder.file and sm.alive['controlsState']:
          # A CAN error also invalidates ordinary control telemetry. The alert
          # still arrives and can be recorded during that invalid interval.
          fault = sm['controlsState'].alertType.partition('/')[0]
          if fault in VEHICLE_FAULT_ALERTS and fault != previous_fault:
            recorder.fault(vehicle_fault_sample(sm, start, cs))
          previous_fault = fault
        else:
          previous_fault = ''
      except OSError as exc:
        error = str(exc)
        try:
          recorder.close('storage_error')
        except OSError:
          if recorder.file:
            recorder.file.close()
            recorder.file = None
      if tick % 5 == 0 or not onroad or not health.get("onroad"):
        ds = sm['deviceState']
        health = dict(published_at_unix=time.time(), onroad=onroad, recording=bool(recorder.file and healthy),
          recording_enabled=recording_enabled, screen_style=screen_style(),
          session=recorder.session, samples=recorder.summary.get('samples', 0), error=error,
          model=params.get('Model', encoding='utf-8') or 'unknown',
          cpu_percent=list(ds.cpuUsagePercent), memory_percent=ds.memoryUsagePercent,
          max_cpu_temp_c=max(ds.cpuTempC, default=0), free_space_percent=ds.freeSpacePercent,
          services={s: dict(alive=bool(sm.alive[s]), valid=bool(sm.valid[s])) for s in required},
          model_ms=finite(sm['modelV2'].modelExecutionTime * 1000) if sm.alive['modelV2'] else None,
          frame_drop_percent=finite(sm['modelV2'].frameDropPerc) if sm.alive['modelV2'] else None,
          disk_budget_bytes=MAX_TOTAL_BYTES)
        if screenless and not onroad:
          health.update(screenless_stats())
        health['junction_inputs_valid'] = bool(junction_inputs_valid)
        health['junction'] = junction
        health['offline_fork'] = junctions.status()
        recovery = recovery_snapshot(params_memory, time.time()) if onroad and healthy else None
        health['centering_active'] = bool(recovery and recovery['trim'])
        health['shadow_enabled'] = shadow is not None
        if window and healthy and recorder.file and 0 <= start - window['end_mono'] <= .15:
          health['driver_choice_preview'] = window['choice']
        # Keep the health endpoint's carState key for existing clients.
        vehicle_health = health['services'].pop('frogpilotCarState')
        health['services']['carState'] = dict(alive=vehicle_health['alive'] and cs is not None,
                                               valid=vehicle_health['valid'] and cs is not None)
        health['metric'] = params.get_bool('IsMetric')
        health['free_space_bytes'] = get_available_bytes()
        # Advisory only. The reboot coordinator independently checks every condition.
        health['reboot_hint'] = disengagement_snapshot(sm, time.monotonic(), params)[1]
      # The phone needs steering status even with trace recording disabled.
      if onroad and sample is None:
        sample = dict(recovery=recovery_snapshot(params_memory, time.time()))
      health['cockpit'] = live_cockpit(sm, time.monotonic(), cs, sample) if onroad else None
      traffic = surroundings.update(sm, time.monotonic(), health['cockpit'])
      if health['cockpit'] is not None:
        health['cockpit']['traffic'] = traffic
      # Only anonymous, car-relative geometry is eligible for recordings.
      # Turn text and the active destination stay behind the paired API.
      health.pop('_guidance', None)
      health.pop('_destination', None)
      if not onroad and guide:
        guide.reset(None)
      if onroad:
        try:
          fix = position(sm, now)
          valid_car = cs is not None and cs.canValid and fresh(sm, 'frogpilotCarState', now, .25)
          route, detail, destination = {}, {}, None
          if guide:
            route, detail = guide.update(fix, cs.vEgo if valid_car else 0., now)
            destination = guide.dest
          elif fix:
            route, detail = display_route.native(sm, now)
            destination = params.get('NavDestination')
          if detail and destination:
            health.update(_guidance=detail, _destination=display_route.route_id(destination))
          if health['cockpit'] is not None and valid_car:
            streets = junctions.streets(*fix, now) if fix else {}
            signs = features(sm['frogpilotCarState'], now, streets, route)
            movement = motion.update(sm, cs, signs, now)
            if movement:
              signs['motion'] = movement
            if signs:
              health['cockpit']['streets'] = signs
              health['cockpit']['limit'] = signs.get('limit')
        except Exception:
          # Damaged tiles, invalid directions or a failure in the optional
          # display must never interrupt telemetry.
          motion.reset()
      health['published_at_unix'] = time.time()
      health['recording'] = bool(recorder.file and healthy)
      health['error'] = error
      params_memory.put(HEALTH_KEY, json.dumps(health, allow_nan=False))
      tick += 1
      deadline = start + (.2 if onroad else 1.)
      window = None
      if shadow and onroad and recording_enabled and healthy and recorder.file:
        window = shadow.collect(deadline)
      elif shadow:
        shadow.choice.reset()
        shadow.shadow.reset()
      if deadline > time.monotonic():
        time.sleep(max(0., deadline - time.monotonic()))
  finally:
    if guide:
      guide.worker.shutdown(wait=False, cancel_futures=True)
    junctions.worker.shutdown(wait=False, cancel_futures=True)
    recorder.close('shutdown')


if __name__ == '__main__':
  main()
