import io
import json
from types import SimpleNamespace as State

import pytest
import zstandard

from cereal import messaging
from openpilot.selfdrive.frogpilot import steering_trace as trace


@pytest.fixture
def recorder(tmp_path, monkeypatch):
  monkeypatch.setattr(trace, 'Params', lambda: State(get=lambda *a, **kw: 'test-revision'))
  monkeypatch.setattr(trace, 'read_toadpilot_config', lambda _: State(telemetry=True))
  monkeypatch.setattr(messaging, 'sub_sock', lambda k: k)
  return trace.SteeringTrace(tmp_path, 'test-boot')


def read(path):
  with path.open('rb') as raw, zstandard.ZstdDecompressor().stream_reader(raw, read_across_frames=True) as r:
    return [json.loads(line) for line in io.BufferedReader(r)]


def packet(name, bus, address, payload, ns, valid=True):
  msg = messaging.new_message(name, size=1)
  msg.logMonoTime, msg.valid = ns, valid
  f = getattr(msg, name)[0]
  f.src, f.address, f.dat = bus, address, payload
  return messaging.log_from_bytes(msg.to_bytes())


def test_transmit_return_reject_sensor_timestamps_and_filters(recorder):
  torque = bytes.fromhex('fbff540039')
  for i, (name, bus) in enumerate([('sendcan', 0), ('can', 128), ('can', 192), ('can', 2)]):
    recorder.can_packet(packet(name, bus, 740, torque, 1000+i), name, 7.1+i)
  for addr in (37, 401, 608, 610, 835):
    recorder.can_packet(packet('can', 0, addr, bytes(8), 2000+addr, False), 'can', 300.)
  recorder.flush(3000)
  saved = read(recorder.path)
  assert len(saved) == 1
  block = saved[0]
  assert block['boot'] == 'test-boot' and block['revision'] == 'test-revision'
  rows = block['rows']
  assert rows[0] == [1000, 'sendcan', True, 7.1, [[0, 740, torque.hex()]]]
  assert [r[0] for r in rows[:4]] == [1000, 1001, 1002, 1003]
  assert [r[4][0][0] for r in rows[:4]] == [0, 128, 192, 2]
  assert [r[4][0][1] for r in rows[4:]] == [37, 401, 608, 610]
  assert all(r[2:4] == [False, 300.] for r in rows[4:])


def test_signals_use_native_clocks_and_preserve_all_publications(recorder, monkeypatch):
  queue = {k: [] for k in trace.SIGNALS}
  for index, name in enumerate(queue):
    m = messaging.new_message(name)
    m.valid, m.logMonoTime = True, 3_000_000_000 + index
    data = getattr(m, name)
    if name == 'carControl':
      data.latActive, data.actuators.steer = True, -.2
      queue[name].append(messaging.log_from_bytes(m.to_bytes()))
      m.clear_write_flag()
      m.logMonoTime += 10_000_000
      data.actuators.steer = -.15
    elif name == 'carOutput':
      out = data.actuatorsOutput
      out.toadPilotHighTorqueTargetCan = -261
      out.steerOutputCan, out.toadPilotSteerRequest = -172, True
    elif name == 'controlsState':
      p = data.lateralControlState.init('torqueState')
      p.active, p.i = True, -.102
    elif name == 'frogpilotCarState':
      data.init('vehicleState').steeringTorqueEps = -122.
    elif name == 'modelV2':
      data.frameId = 22
      data.action.desiredCurvature = float('nan')
    queue[name].append(messaging.log_from_bytes(m.to_bytes()))
  monkeypatch.setattr(messaging, 'drain_sock', queue.get)
  recorder.poll()
  recorder.flush(4_000_000_000)
  rows = read(recorder.path)[0]['rows']
  assert len(rows) == len(trace.SIGNALS)+1
  assert [row[0] for row in rows[:2]] == [3_000_000_000, 3_010_000_000]
  assert [row[4][1] for row in rows[:2]] == pytest.approx([-.2, -.15])
  assert all(len(values) == len(trace.SIGNALS[name]) for _, name, _, _, values in rows)
  records = {name: dict(zip(trace.SIGNALS[name], vals)) for _, name, _, _, vals in rows}
  assert records['controlsState']['i'] == pytest.approx(-.102)
  assert records['carOutput']['returned_can'] == -172
  assert records['carOutput']['target_can'] == -261
  assert records['frogpilotCarState']['eps'] == -122.
  assert records['modelV2']['frame'] == 22 and records['modelV2']['desired_curvature'] is None


def test_rotation_uses_sequence_across_boot_and_preserves_other_files(recorder):
  recorder.max_files = 2
  recorder.max_bytes = 260
  recorder.root.mkdir()
  other = recorder.root / 'startup.jsonl'
  other.write_bytes(b'original')
  for i in range(4):
    recorder.rows.append([i, 'can', True, 1., [[128, 740, 'fbff540039']]])
    recorder.flush(100+i)
    recorder.path = None
  files = sorted(recorder.root.glob('*.zst'))
  assert len(files) == 2
  assert [read(f)[0]['rows'][0][0] for f in files] == [2, 3]
  assert other.read_bytes() == b'original'


@pytest.mark.parametrize('disabled,free', [(True, 100_000_000), (False, 50)])
def test_skip_telemetry_or_low_space(recorder, monkeypatch, disabled, free):
  monkeypatch.setattr(trace, 'read_toadpilot_config', lambda _: State(telemetry=not disabled))
  monkeypatch.setattr(trace.shutil, 'disk_usage', lambda _: State(free=free))
  recorder.rows.append([1, 'can', True, 1., []])
  recorder.flush(3)
  assert not recorder.rows and recorder.path is None


def test_interrupted_write_preserves_previous_frames(recorder):
  for i in range(3):
    recorder.rows.append([i, 'can', True, 1., [[128, 740, 'fbff540039']]])
    recorder.flush(200+i)
  raw = recorder.path.read_bytes()
  recorder.path.write_bytes(raw[:-25])
  assert [b['rows'][0][0] for b in read(recorder.path)] == [0, 1]
