"""Read-only Camry packet evidence for the external cruise fault recorder."""
import json
import math
import shutil
import time
from pathlib import Path

import zstandard

from cereal import messaging
from openpilot.common.params import Params
from openpilot.selfdrive.frogpilot.toadpilot import read_toadpilot_config

# Keep the producer timestamp, validity and age for every service separately.
# The sendcan published now normally appears in the next carOutput.
SIGNALS = {
  'carControl': ('lat_active', 'steer', 'curvature'),
  'carOutput': ('target_can', 'returned_can', 'request', 'steer'),
  'controlsState': ('start_ns', 'model_ns', 'desired_curvature', 'curvature', 'active', 'p', 'i', 'd', 'f',
                    'output', 'desired_mps2', 'wheel_mps2', 'saturated'),
  'frogpilotCarState': ('can_valid', 'speed', 'angle', 'rate', 'driver', 'pressed', 'eps', 'temporary', 'permanent'),
  'modelV2': ('frame', 'desired_curvature', 'left_y', 'right_y', 'left_prob', 'right_prob'),
  'liveParameters': ('roll', 'angle_offset', 'ratio', 'stiffness'),
  'liveTorqueParameters': ('use', 'factor', 'offset', 'friction'),
  'liveDelay': ('delay',),
}
# LKA, companion LTA, steering angle, torque sensor and EPS status.
STEERING_IDS = frozenset((0x2E4, 0x191, 0x25, 0x260, 0x262))


def signals(name, data):
  if name == 'carControl':
    return data.latActive, data.actuators.steer, data.actuators.curvature
  if name == 'carOutput':
    out = data.actuatorsOutput
    return out.toadPilotHighTorqueTargetCan, out.steerOutputCan, out.toadPilotSteerRequest, out.steer
  if name == 'controlsState':
    state = data.lateralControlState
    if state.which() == 'torqueState':
      p = state.torqueState
      return (data.startMonoTime, data.lateralPlanMonoTime, data.desiredCurvature, data.curvature, p.active,
              p.p, p.i, p.d, p.f, p.output, p.desiredLateralAccel, p.actualLateralAccel, p.saturated)
  if name == 'frogpilotCarState' and data._has('vehicleState'):
    s = data.vehicleState
    return (s.canValid, s.vEgo, s.steeringAngleDeg, s.steeringRateDeg, s.steeringTorque, s.steeringPressed,
            s.steeringTorqueEps, s.steerFaultTemporary, s.steerFaultPermanent)
  if name == 'modelV2':
    left = right = lp = rp = None
    if len(data.laneLines) >= 3 and len(data.laneLineProbs) >= 3 and len(data.laneLines[1].y) and len(data.laneLines[2].y):
      left, right = data.laneLines[1].y[0], data.laneLines[2].y[0]
      lp, rp = data.laneLineProbs[1], data.laneLineProbs[2]
    return data.frameId, data.action.desiredCurvature, left, right, lp, rp
  if name == 'liveParameters':
    return data.roll, data.angleOffsetDeg, data.steerRatio, data.stiffnessFactor
  if name == 'liveTorqueParameters':
    return data.useParams, data.latAccelFactorFiltered, data.latAccelOffsetFiltered, data.frictionCoefficientFiltered
  if name == 'liveDelay':
    return (data.lateralDelay,)
  return None


class SteeringTrace:
  """Independent compressed seconds. Rotate globally by sequence, even if the wall clock resets."""
  max_bytes = 8 * 1024 * 1024
  max_files = 16

  def __init__(self, root, boot):
    self.root = Path(root) / 'steering'
    self.boot = boot
    self.params = Params()
    self.sockets = {name: messaging.sub_sock(name) for name in SIGNALS}
    self.rows = []
    self.compressor = zstandard.ZstdCompressor(level=1, write_checksum=True)
    self.path = None
    self.last_flush = time.monotonic_ns()

  def can_packet(self, msg, name, age_ms):
    frames = [[f.src, f.address, f.dat.hex()] for f in getattr(msg, name) if f.address in STEERING_IDS]
    if frames:
      self.rows.append((msg.logMonoTime, name, msg.valid, age_ms, frames))

  def poll(self):
    for name, socket in self.sockets.items():
      for msg in messaging.drain_sock(socket):
        vals = signals(name, getattr(msg, name))
        if vals is None:
          continue
        age_ms = round((time.monotonic_ns() - msg.logMonoTime) * 1e-6, 1)
        clean = [None if isinstance(x, float) and not math.isfinite(x) else x for x in vals]
        self.rows.append((msg.logMonoTime, name, msg.valid, age_ms, clean))
    now = time.monotonic_ns()
    if now - self.last_flush >= 1_000_000_000 or len(self.rows) >= 2000:
      self.flush(now)

  def flush(self, now):
    self.last_flush = now
    if not self.rows:
      return
    if not read_toadpilot_config(self.params).telemetry or shutil.disk_usage(self.root.parent).free < 2 * self.max_bytes:
      self.rows.clear()
      return
    # A partial final frame after power loss leaves earlier seconds decodable.
    block = dict(version=1, boot=self.boot, revision=self.params.get('GitCommit', encoding='utf-8'),
                 mono_ns=now, unix_ns=time.time_ns(), rows=self.rows)
    data = self.compressor.compress((json.dumps(block, separators=(',', ':'), allow_nan=False) + '\n').encode())
    if len(data) > self.max_bytes:
      raise ValueError('steering block exceeds the segment size')
    if self.path is None or self.path.stat().st_size + len(data) > self.max_bytes:
      self.root.mkdir(mode=0o700, exist_ok=True)
      segments = sorted(self.root.glob('steer-' + '[0-9]' * 12 + '.jsonl.zst'))
      seq = int(segments[-1].name[6:18]) + 1 if segments else 1
      self.path = self.root / f'steer-{seq:012d}.jsonl.zst'
      with self.path.open('xb') as out:
        out.write(data)
      for old in segments[:max(0, len(segments) + 1 - self.max_files)]:
        old.unlink()
    else:
      with self.path.open('ab') as out:
        out.write(data)
    self.rows.clear()
