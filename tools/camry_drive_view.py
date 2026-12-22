"""Bounded, read-only Camry live view. Only the new capture directory is written."""
import argparse
from contextlib import nullcontext
from datetime import datetime
import io
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time

import zstandard

BASE = Path('/data/toadpilot')
FRESH = dict(carState=.07, carControl=.07, carOutput=.07, controlsState=.07, modelV2=.13,
             liveLocationKalman=.15, liveParameters=.35, longitudinalPlan=.2, frogpilotPlan=.2,
             frogpilotCarState=.2, radarState=.2, navInstruction=1.)
REQUIRED = ('carState', 'carControl', 'carOutput', 'controlsState', 'modelV2')


def memory_kib():
  # Message buffers are shared with other processes. Track anonymous pages
  # separately and leave room for the rest of the device.
  def field(path, key):
    with open(path) as f:
      for line in f:
        if line.startswith(key + ':'):
          return int(line.split()[1])
    raise RuntimeError(f'Missing {key} in {path}')
  return field('/proc/meminfo', 'MemAvailable'), field('/proc/self/status', 'RssAnon')


def change_meta(model):
  from cereal import log
  meta = model.meta
  prob = meta.desireState
  def value(index):
    return prob[index] if len(prob) > index and math.isfinite(prob[index]) else None
  return dict(lc=str(meta.laneChangeState), lc_direction=str(meta.laneChangeDirection),
              lc_prob=[value(log.Desire.laneChangeLeft), value(log.Desire.laneChangeRight)])


class ChangeWatch:
  """Report observed state and input transitions. A zero command alone cannot prove why it was held."""
  def __init__(self):
    self.previous = None
    self.stamp = None
    self.until = 0.

  def update(self, x):
    stamp = x['ts']['carState'] * 1.e-9
    if self.stamp is not None:
      if stamp <= self.stamp:
        return
      if stamp - self.stamp > .035:
        self.previous = None
    self.stamp = stamp
    if any(x['blink']) or x['lc'] != 'off':
      self.until = stamp + 1.
    if stamp > self.until:
      self.previous = None
      return
    state = (x['lc'], x['lc_direction'], *x['blink'], *x['blind'], x['pressed'], x['lat'])
    if self.previous != state:
      self.previous = state
      keys = ('frame', 'ts', 'lc', 'lc_direction', 'lc_prob', 'blink', 'blind', 'pressed', 'torque',
              'lat', 'angle', 'mk', 'des', 'est', 'req', 'target', 'sent')
      print('CHANGE', json.dumps({k: x[k] for k in keys}, separators=(',', ':'), allow_nan=False), flush=True)


def show(x):
  if 'user_flag_ns' in x or 'bad_core' in x:
    print(json.dumps(x), flush=True)
    return
  s = x.get('recovery') or {}
  fresh = 0 <= s.get('age_s', 100.) <= .40
  lane = x.get('lane') or {}
  offset = (x.get('path_evidence') or {}).get('left_of_center_m')
  radar = next((l for l in (x['radar_leads'] or []) if l['slot'] == 0 and l['radar']), {}) if 'radarState' not in x['bad'] else {}
  status = s.get('gate') or s.get('state') if fresh else 'stale'
  plan = x.get('planner_target') if 'longitudinalPlan' not in x['bad'] else None
  width = lane['right_y_m'] - lane['left_y_m'] if lane else None
  def fmt(value, digits=2):
    return '-' if value is None else str(round(value, digits))
  print(datetime.fromtimestamp(x['t']).strftime('%T.%f')[:-3], fmt(x['mono'], 3), fmt(x['speed']*2.23694, 1),
        int(x['lat_active']), int(x['long_active']), int(x['steering_pressed']), int(x['gas_pressed']), int(x['brake_pressed']),
        fmt(lane.get('left_prob')), fmt(lane.get('right_prob')), fmt(width), fmt(offset*100 if offset is not None else None, 1),
        status, (s.get('wide_cue') or s.get('wide_blocked_by')) if fresh else '-', fmt(x['requested_steer'], 3),
        fmt(x['output_steer'], 3), fmt(radar.get('gap')), radar.get('track', '-'), fmt(plan), fmt(x['requested_accel']),
        fmt(x['output_accel']), fmt(x['accel']), 'EPS' if x.get('fault') else '-', flush=True)


EXTRA = dict(liveCalibration=.6, liveTorqueParameters=.55, liveDelay=.55)


def lane_context(x, health, left_outer_prob):
  """Record hints for review. A shoulder or a cue alone cannot identify a lane."""
  if math.isfinite(left_outer_prob):
    x['outer_left_prob'] = round(left_outer_prob, 3)
  lane = x.get('lane') or {}
  edge = x.get('road') or []
  if (edge and x.get('rstd') and 0. <= x['rstd'][0] <= .25 and edge[0][0] and edge[0][1]
      and abs(edge[0][0][0]) < .01 and lane.get('left_y_m') is not None):
    gap = lane['left_y_m'] - edge[0][1][0]
    if math.isfinite(gap):
      x['left_edge_gap_m'] = round(gap, 3)
      if -.1 <= gap < 1.8 and 0 <= left_outer_prob < .25 and min(x['prob']) >= .90:
        x['possible_leftmost'] = True
  age = x['t'] - health.get('published_at_unix', 0.)
  cue = health.get('junction')
  if 0. <= age <= 1.5 and health.get('onroad') and health.get('junction_inputs_valid'):
    x['offline_fork'] = health.get('offline_fork')
  if (0. <= age <= 1.5 and health.get('onroad') and health.get('junction_inputs_valid') and isinstance(cue, dict)
      and cue.get('kind') in ('fork', 'fork_candidate', 'exit', 'merge')):
    x['junction'] = {k: cue.get(k) for k in ('kind', 'source', 'side', 'distance_m', 'camera')}
    x['junction_age_s'] = round(age, 3)


class CenteringWatch:
  """Flag excursions for inspection without changing the telemetry or controls."""
  def __init__(self):
    self.level = 0
    self.last_context = -10.
    self.start = self.cue = None
    self.stamp = self.last = self.loss = self.run = -1.

  def update(self, x):
    t = x['mono']
    if self.stamp >= t:
      return
    if t - self.stamp > .2:
      self.level = 0
      self.start = self.cue = None
    self.stamp = t
    evidence = x.get('path_evidence') or {}
    left = evidence.get('left_of_center_m')
    status = x.get('recovery') or {}
    if not 0 <= status.get('age_s', 1.) <= .4:
      status = {}
    cue = x.get('junction')
    # Keep fork and width transitions visible even when geometry is rejected.
    state = ((cue or {}).get('kind'), status.get('wide_cue'), status.get('wide_side'),
             bool(status.get('wide_opening')), bool(status.get('wide_prompt_only')))
    if state != self.cue and (any(state) or self.cue and any(self.cue)):
      event = dict(mono=t, frame=x['frame'], junction=cue, offline=x.get('offline_fork'), age=status.get('age_s'),
                   prob=x['prob'], near=x.get('lane'), **{k: v for k,v in status.items() if k.startswith('wide_')})
      print('CUE', json.dumps(event, separators=(',', ':')), flush=True)
    self.cue = state
    if (not x['lat_active'] or evidence.get('geometry') != 'valid' or left is None
        or len(x['prob']) != 2 or min(x['prob']) < (status.get('confidence_pct') or 60) / 100):
      self.level, self.start = 0, None
      return
    ordinary = (not status.get('wide_side') and not x['steering_pressed'] and not x['brake_pressed']
                and not x['left_blinker'] and not x['right_blinker'] and x['lc'] == 'off')
    if not ordinary or abs(left) < .10:
      self.start = None
    elif self.start is None or left * self.start[1] <= 0.:
      self.start = (t, left)
    if (cue or x.get('possible_leftmost') or abs(left) >= .20) and t-self.last_context >= 1.:
      self.last_context = t
      event = dict(mono=t, left_cm=round(100*left, 1), prob=x['prob'], junction=cue,
                   age_s=x.get('junction_age_s'), possible_leftmost=x.get('possible_leftmost'),
                   left_edge_gap_m=x.get('left_edge_gap_m'), left_outer=x.get('outer_left_prob'),
                   wide=status.get('wide_side'), source=status.get('reference'), blind=x['left_blindspot'],
                   midpoint=status.get('midpoint_check'))
      print('LANE', json.dumps(event, separators=(',', ':')), flush=True)
    level = sum(abs(left) >= threshold for threshold in (.10, .15, .20, .30, .50, .70))
    if abs(left) < .08:
      self.level = 0
    loss = status.get('last_midpoint_loss') or {}
    run = status.get('last_run') or {}
    lost, ended = loss.get('mono') or -1., run.get('last') or -1.
    new_loss = self.loss < lost and 0 <= t-lost <= .6
    new_run = self.run < ended and 0 <= t-ended <= .6
    if not level or (level <= self.level and not (new_loss or new_run or t-self.last >= 1.)):
      return
    self.level, self.last = max(level, self.level), t
    self.loss, self.run = max(lost, self.loss), max(ended, self.run)
    event = dict(mono=t, frame=x['frame'], left_cm=round(100*left, 1), path_m=evidence.get('path_left_of_center_m'),
                 ahead_m=evidence.get('lookahead_m'), prob=[round(p, 2) for p in x['prob']],
                 blind=[x['left_blindspot'], x['right_blindspot']], driver=x['steering_pressed'],
                 torque=x['driver_torque'], angle=x['steering_angle_deg'], model=x['model_curvature'],
                 desired=x['requested_curvature'], request=x['requested_steer'], returned=x['output_steer'],
                 source=status.get('reference'), wide=status.get('wide_side'), gate=status.get('gate'),
                 age_s=status.get('age_s'))
    if self.start:
      elapsed, progress = t-self.start[0], abs(self.start[1])-abs(left)
      event.update(off_center_s=round(elapsed, 2), progress_cm=round(progress*100, 1),
                   stalled=elapsed >= 1. and progress < .01)
    event.update(condition=status.get('condition'), state=status.get('state'), run_ticks=status.get('run_ticks'),
                 midpoint=status.get('midpoint_check'), junction=cue, clear_s=status.get('junction_clear_s'),
                 lane=x.get('lane'), wheel=x.get('measured_curvature'), terms=x.get('torque'))
    if new_loss:
      event['loss'] = [lost, loss.get('reason'), loss.get('before'), loss.get('after')]
    if new_run:
      event['run'] = [run.get('start'), ended, run.get('peak_mps2'), run.get('reason'), run.get('blocked_by')]
    print('CENTER', json.dumps(event, separators=(',', ':')), flush=True)


def steering_sample(sm, now, wall):
  """One car-state update. Join geometry on the exact model publication time."""
  from openpilot.selfdrive.frogpilot.diagnostics import torque_evidence

  def fresh(k, limit):
    stamp = sm.logMonoTime[k]
    return stamp > 0 and sm.valid[k] and sm.alive[k] and 0 <= now - stamp*1e-9 <= limit

  cs = sm['carState']
  if not (sm.updated['carState'] and cs.canValid and all(fresh(k, .10 if k == 'modelV2' else .03) for k in REQUIRED)):
    return None
  cc, out, controls, model = sm['carControl'], sm['carOutput'].actuatorsOutput, sm['controlsState'], sm['modelV2']
  row = dict(mono=now, t=wall, ts={k: sm.logMonoTime[k] for k in REQUIRED}, frame=model.frameId,
             v=cs.vEgo, gear=str(cs.gearShifter), standstill=cs.standstill, lat=cc.latActive, brake=cs.brakePressed,
             gas=cs.gasPressed, pressed=cs.steeringPressed, torque=cs.steeringTorque, eps=cs.steeringTorqueEps,
             angle=cs.steeringAngleDeg, rate=cs.steeringRateDeg, blind=[cs.leftBlindspot, cs.rightBlindspot],
             blink=[cs.leftBlinker, cs.rightBlinker], fault=cs.steerFaultTemporary or cs.steerFaultPermanent,
             mk=model.action.desiredCurvature, des=controls.desiredCurvature, est=controls.curvature,
             req=cc.actuators.steer, ret=out.steer, request=out.toadPilotSteerRequest,
             target=out.toadPilotHighTorqueTargetCan, sent=out.steerOutputCan,
             terms=torque_evidence(sm, now) if cc.latActive else None, **change_meta(model))
  for k, limit in (('liveParameters', .30), ('liveLocationKalman', .15), *EXTRA.items()):
    if not fresh(k, limit):
      continue
    data = sm[k]
    row['ts'][k] = sm.logMonoTime[k]
    if k == 'liveParameters':
      row['params'] = [data.angleOffsetDeg, data.roll]
    elif k == 'liveLocationKalman':
      row['location_ok'] = data.inputsOK and data.sensorsOK and data.posenetOK and data.deviceStable
    elif k == 'liveCalibration':
      row['cal'] = str(data.calStatus)
    elif k == 'liveTorqueParameters':
      row['tune'] = [data.latAccelFactorFiltered, data.latAccelOffsetFiltered, data.frictionCoefficientFiltered, data.useParams]
    elif k == 'liveDelay':
      row['delay'] = data.lateralDelay
  return row


def inspect(directory, at, steering=False):
  if at == 'last':
    last = None
    with (directory/'marks.jsonl').open() as marks:
      for line in marks:
        if line.endswith('\n') and line.strip():
          last = line
    if not last:
      raise SystemExit('No sidebar marks here. Choose --at with a monotonic time from view.log.')
    center = json.loads(last)['user_flag_ns'] * 1e-9
  else:
    center = float(at)
  count = 0
  source = directory/('steering.zst' if steering else 'samples.zst')
  if not source.exists():
    raise SystemExit(f'Missing {source.name} for this watch.')
  with source.open('rb') as raw:
    with io.BufferedReader(zstandard.ZstdDecompressor().stream_reader(raw, read_across_frames=True)) as rows:
      for row in rows:
        if not row.endswith(b'\n'):
          continue
        x = json.loads(row)
        if center - 18 <= x['mono'] <= center + 12:
          print(row.decode().rstrip())
          count += 1
  if not count:
    raise SystemExit('No samples around this time in this run.')


def monitor(seconds, steering=False, centering=False):
  from cereal import messaging
  from openpilot.common.params import Params
  from openpilot.selfdrive.frogpilot.diagnostics import driving_sample, recovery_snapshot
  from openpilot.selfdrive.frogpilot.toadpilot import read_toadpilot_config

  os.umask(0o077)
  if memory_kib()[0] < 550000:
    raise SystemExit('Low available memory. No capture started.')
  # driving_sample otherwise loads the geometry code between its first
  # and second observations, leaving a gap in a startup maneuver.
  from openpilot.selfdrive.toad_modeld import path_recovery  # noqa: F401

  sm = messaging.SubMaster(list(FRESH) + (list(EXTRA) if steering else []), poll='carState' if steering else 'modelV2')
  flags = messaging.sub_sock('userFlag')
  params, mem = Params(), Params('/dev/shm/params')
  if not params.get_bool('IsOnroad') or not read_toadpilot_config(params).telemetry:
    raise SystemExit('Drive logging is off or the device is offroad. No capture started.')
  boot = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
  out = Path(tempfile.mkdtemp(prefix='drive-', dir=BASE))
  print(out, flush=True)
  meta = dict(boot=boot, started=time.time(), steering=steering, manager=(params.get('GitCommit') or b'').decode(),
              installed=subprocess.check_output(['git', 'rev-parse', 'HEAD'], text=True).strip())
  print(json.dumps(meta), flush=True)
  (out/'session.json').write_text(json.dumps(meta))
  print('PT mono mph lat long steerPress gas brake leftProb rightProb widthM leftCm state wide steerReq steerOut radarM track plan accelReq accelOut measured fault', flush=True)
  deadline = time.monotonic() + seconds
  check = display = 0.
  batch, ticks = [], []
  saved_ticks = 0
  pause = out/'stop'
  watch = CenteringWatch() if centering else None
  changes = ChangeWatch() if steering else None
  peak_anon = 0
  count = errors = 0
  last = None
  h = {}
  trace = (out/'steering.zst').open('xb') if steering else nullcontext()
  with trace as high, (out/'samples.zst').open('xb') as raw, (out/'marks.jsonl').open('x') as marks:
    def flush():
      for rows, dest in ((batch, raw), (ticks, high)):
        if rows:
          dest.write(zstandard.compress(('\n'.join(rows)+'\n').encode(), 1))
          dest.flush()
          rows.clear()
    try:
      while time.monotonic() < deadline:
        sm.update(50 if steering else 75)
        if pause.exists():
          break
        now, wall = time.monotonic(), time.time()
        if now >= check:
          check = now + 1.
          available, anon = memory_kib()
          peak_anon = max(anon, peak_anon)
          if available < 550000 or anon > 49152:
            print('Memory limit reached. Available and anonymous KiB', available, anon, flush=True)
            break
          if (not params.get_bool('IsOnroad') or not read_toadpilot_config(params).telemetry
              or shutil.disk_usage(out).free < 256 * 1024**2):
            break
          try:
            st = json.loads(mem.get('ToadPilotSteeringStatus') or b'{}')
            h = json.loads(mem.get('ToadPilotHealth') or b'{}')
            if not 0 <= wall - st.get('published_at_unix', 0) <= 1.2:
              st = {}
            if not 0 <= wall - h.get('published_at_unix', 0) <= 2.:
              h = {}
            active = (st.get('steering_controller'), st.get('path_recovery_version'), st.get('lane_confidence_pct'), h.get('model'))
            if active != last:
              print('controller version confidence model', *active, flush=True)
              last = active
          except (TypeError, ValueError, AttributeError):
            last = None
            h = {}
          flush()
        for flag in messaging.drain_sock(flags):
          stamp = flag.logMonoTime * 1e-9
          if flag.valid and 0 < stamp <= now:
            event = dict(boot=boot, user_flag_ns=flag.logMonoTime, received=now, age_s=round(now-stamp, 3), t=wall)
            marks.write(json.dumps(event)+'\n')
            marks.flush()
            flush()
            show(event)
        if steering:
          try:
            tick = steering_sample(sm, now, wall)
            if tick is not None:
              ticks.append(json.dumps(tick, allow_nan=False, separators=(',', ':')))
              saved_ticks += 1
              changes.update(tick)
          except (ValueError, AttributeError, TypeError, IndexError, KeyError) as exc:
            errors += 1
            if errors <= 3:
              print('Skipped malformed steering sample', str(exc), flush=True)
        if not sm.updated['modelV2'] and (sm.alive['modelV2'] or now < display):
          continue
        bad = [k for k, age in FRESH.items() if not (sm.valid[k] and sm.alive[k] and 0 <= now - sm.logMonoTime[k]*1e-9 <= age)]
        cs = sm['carState']
        if not sm.updated['modelV2'] or not cs.canValid or any(k in bad for k in REQUIRED):
          if now >= display:
            show(dict(mono=now, bad_core=bad, can_valid=bool(cs.canValid), model_updated=sm.updated['modelV2']))
            display = now+1.
          continue
        try:
          s = recovery_snapshot(mem, wall)
          m = sm['modelV2']
          x = driving_sample(sm, now, cs, (s or {}).get('confidence_pct') or 90)
          x.update(boot=boot, bad=bad, ts={k: sm.logMonoTime[k] for k in FRESH}, gear=str(cs.gearShifter),
                   frame=m.frameId, recovery=s, active=last, steer_eps=cs.steeringTorqueEps,
                   fault=bool(cs.steerFaultPermanent or cs.steerFaultTemporary), steering_rate=cs.steeringRateDeg,
                   wheels=[cs.wheelSpeeds.fl, cs.wheelSpeeds.fr, cs.wheelSpeeds.rl, cs.wheelSpeeds.rr],
                   lines=[[list(y.x), list(y.y)] for y in (m.laneLines[1], m.laneLines[2], m.position)],
                   prob=list(m.laneLineProbs)[1:3], std=list(m.laneLineStds)[1:3],
                   road=[[list(y.x), list(y.y)] for y in m.roadEdges], rstd=list(m.roadEdgeStds),
                   turn=str(m.meta.turnDirection), v=cs.vEgo, now=now, **change_meta(m))
          if watch is not None and len(m.laneLineProbs) >= 4:
            lane_context(x, h, m.laneLineProbs[0])
          if 'liveLocationKalman' not in bad:
            ll = sm['liveLocationKalman']
            r = ll.orientationNED
            if ll.inputsOK and ll.sensorsOK and ll.deviceStable and r.valid and len(r.value) and len(r.std):
              x['roll_rad'], x['roll_std_rad'] = r.value[0], r.std[0]
          x['alert'] = sm['controlsState'].alertType
          if 'frogpilotCarState' not in bad:
            x['brake_lights'] = sm['frogpilotCarState'].brakeLights
          if 'longitudinalPlan' not in bad:
            plan = sm['longitudinalPlan']
            x['fcw'] = plan.fcw
            x['plan'] = [list(plan.speeds)[:9], list(plan.accels)[:9], list(plan.jerks)[:9]]
          if 'radarState' in bad:
            x['radar_leads'] = []
          batch.append(json.dumps(x, allow_nan=False, separators=(',', ':')))
          count += 1
          if watch is not None:
            watch.update(x)
          if now >= display:
            show(x)
            display = now+1.
        except (ValueError, AttributeError, TypeError, IndexError, KeyError) as exc:
          errors += 1
          if errors <= 3:
            print('Skipped malformed sample', str(exc), flush=True)
    finally:
      flush()
      if steering:
        print('steering', saved_ticks, 'ticks', flush=True)
      print('end', out, count, 'samples', errors, 'malformed', peak_anon, 'peak sampled anonymous KiB', flush=True)


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--seconds', type=float, default=900.)
  parser.add_argument('--read', type=Path)
  parser.add_argument('--steering', action='store_true', help='also record, or read, car-state-rate steering data')
  parser.add_argument('--centering', action='store_true', help='include steering capture and show live lane offset events')
  parser.add_argument('--at', default='last', help='monotonic seconds or last sidebar mark from --read')
  opts = parser.parse_args()
  if opts.read:
    inspect(opts.read, opts.at, opts.steering)
  elif math.isfinite(opts.seconds) and 0 < opts.seconds <= 3600:
    monitor(opts.seconds, opts.steering or opts.centering, opts.centering)
  else:
    parser.error('--seconds must be in (0, 3600]')
