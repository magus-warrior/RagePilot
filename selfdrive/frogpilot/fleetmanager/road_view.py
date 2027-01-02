"""Road H.264 for paired phones and an on-demand local offroad preview."""
from contextlib import contextmanager
import json
import os
import subprocess
from pathlib import Path
import struct
import threading
import time

from flask import Response, abort, jsonify, render_template, request, send_file, stream_with_context

REPLAYS = Path('/data/ragepilot/drive-replay')
stream_lock = threading.Lock()


APEX_STATE = Path('/dev/shm/ragepilot-apex/latest')


def apex_record(idx, now):
  """Only for negotiated road previews. Never wait for a result or alter the camera packet."""
  try:
    with APEX_STATE.open('rb') as f:
      snapshot = json.loads(f.read(25600))
    result = snapshot['result']
    stamp = idx.timestampEof
    age = now - int(result['timestamp_eof_ns'])
    if not (0 < stamp <= now < stamp + 250_000_000 and 0 <= age < 250_000_000):
      return b''
    value = dict(version=1, camera='road', stream='qRoad', frame_id=idx.frameId,
                 encode_id=idx.encodeId, timestamp_eof_ns=str(stamp), age_us=(now-stamp)//1000,
                 session=result['session'], result=result, result_age_us=age//1000, link=snapshot['link'])
    payload = json.dumps(value, separators=(',', ':'), allow_nan=False).encode()
    if len(payload) <= 25600:
      return struct.pack('!IIB', len(payload), idx.frameId, 4) + payload
  except (OSError, KeyError, ValueError, TypeError, RecursionError, OverflowError):
    pass
  return b''


def packets(sock, paired, startup_timeout=0, check_interval=1, apex=None):
  from cereal import log
  # A subscriber already waiting when encoderd binds can time out once
  # even though the publisher is now sending frames. Retry until a keyframe.
  deadline = time.monotonic() + startup_timeout
  last = None
  checked = 0
  header = b''
  while True:
    if time.monotonic() >= checked:
      if not paired():
        return
      checked = time.monotonic()+check_interval
    raw = sock.receive()
    if not raw:
      if last is None and time.monotonic() < deadline:
        continue
      return
    with log.Event.from_bytes(raw) as event:
      packet = event.qRoadEncodeData
      idx = packet.idx
      key = bool(idx.flags & 8)
      if not key and (last is None or idx.encodeId != last+1):
        last = None
        continue
      if key:
        header = packet.header or header
      data = (header if key else b'') + packet.data
      last = idx.encodeId
      record = b''
      if apex and event.valid and apex():
        record = apex_record(idx, time.clock_gettime_ns(time.CLOCK_BOOTTIME))
      yield record + struct.pack('!IIB', len(data), idx.frameId, key) + data


@contextmanager
def road_processes():
  from openpilot.common.basedir import BASEDIR

  # Launch only our own main road camera and hardware encoder. Do not start
  # loggerd, the recorder, or a second copy of a running camera stack.
  env = dict(os.environ, DISABLE_DRIVER="1", DISABLE_WIDE_ROAD="1")
  children = []
  try:
    for directory, exe in (("system/camerad", "camerad"), ("system/loggerd", "encoderd")):
      children.append(subprocess.Popen(["./" + exe], cwd=Path(BASEDIR) / directory, env=env))
    yield children
  finally:
    for child in reversed(children):
      child.terminate()
    for child in reversed(children):
      try:
        child.wait(timeout=2)
      except subprocess.TimeoutExpired:
        child.kill()
        child.wait()


def preview_ready(parked):
  from openpilot.selfdrive.frogpilot.diagnostics import HEALTH_KEY
  from openpilot.selfdrive.frogpilot.ragepilot import read_json_status
  from openpilot.system.hardware.hardwared import OFFROAD_DANGER_TEMP

  health = read_json_status(HEALTH_KEY)
  temp = health.get("max_cpu_temp_c")
  return (parked() and health.get("onroad") is False and
          0 <= time.time() - health.get("published_at_unix", 0) <= 5 and
          isinstance(temp, (int, float)) and temp < OFFROAD_DANGER_TEMP)


def synchronized_packets(video):
  """Send a type-2 overlay packet before its video packet, without delaying video for a model."""
  import cereal.messaging as messaging
  from openpilot.selfdrive.frogpilot.diagnostics import cockpit_snapshot, lane_position, radar_leads

  sm = messaging.SubMaster(["modelV2", "liveCalibration", "radarState"], frequency=20)
  for packet in video:
    sm.update(0)
    now = time.monotonic()
    def fresh(name, age):
      return sm.valid[name] and 0 <= now - sm.logMonoTime[name] * 1e-9 <= age

    frame = struct.unpack_from("!I", packet, 4)[0]
    model = sm["modelV2"]
    if fresh("modelV2", .25) and abs(frame - model.frameId) <= 5:
      calibration = sm["liveCalibration"] if fresh("liveCalibration", 1.) else None
      data = cockpit_snapshot(dict(lane=lane_position(model), radar_leads=radar_leads(sm, now)), model, calibration)
      payload = json.dumps(data, allow_nan=False, separators=(",", ":")).encode()
      yield struct.pack("!IIB", len(payload), frame, 2) + payload + packet
    else:
      yield packet


def wide_packets(ready):
  """Low-rate full-field preview from the existing wide camera, without another encoder process."""
  from io import BytesIO
  import numpy as np
  from PIL import Image
  from msgq.visionipc import VisionIpcClient, VisionStreamType

  camera = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_WIDE_ROAD, True)
  if not camera.connect(False):
    return
  w, h, stride = camera.width, camera.height, camera.stride
  while ready():
    start = time.monotonic()
    frame = camera.recv(300)
    if frame is None or not ready() or not 0 <= time.monotonic() - camera.timestamp_eof * 1e-9 < .35:
      return
    # Each NV12 chroma pair corresponds to one 2x2 block of luma.
    raw = frame.data
    pixels = np.empty((h//2, w//2, 3), dtype=np.uint8)
    pixels[:, :, 0] = raw[:h*stride].reshape(h, stride)[::2, :w:2]
    uv = raw[camera.uv_offset:camera.uv_offset + h//2*stride]
    pixels[:, :, 1:] = uv.reshape(h//2, stride)[:, :w].reshape(h//2, w//2, 2)
    out = BytesIO()
    Image.frombytes("YCbCr", (w//2, h//2), pixels.tobytes()).save(out, "JPEG", quality=80)
    data = out.getvalue()
    yield struct.pack("!IIB", len(data), camera.frame_id, 3) + data
    time.sleep(max(0, .2 - (time.monotonic() - start)))


def register_preview(app, parked, onroad_camera, apex_access=None):
  """Only registered on the loopback server with its same-origin request guard."""
  def negotiate():
    if apex_access and request.headers.get('X-Apex-Vision') == '1':
      check = apex_access()
      if check():
        return check

  @app.route('/road/clock', methods=['HEAD'])
  def clock():
    if not negotiate():
      abort(403)
    return Response(status=204, headers={'X-Apex-Time': str(time.clock_gettime_ns(time.CLOCK_BOOTTIME)),
                                         'Cache-Control': 'no-store'})

  def response(stream):
    if not stream_lock.acquire(blocking=False):
      return jsonify(error="Camera already in use."), 409
    try:
      # Bound stalled writes so a disconnect releases the lock and preview.
      connection = request.environ.get("werkzeug.socket")
      if connection:
        connection.settimeout(2)
      result = Response(stream(), mimetype="application/octet-stream", headers={"Cache-Control": "no-store"})
      result.call_on_close(stream_lock.release)
      return result
    except Exception:
      stream_lock.release()
      raise

  @app.post("/road/drive")
  def drive():
    # Only subscribe. The manager exclusively owns both processes onroad.
    import msgq
    if not onroad_camera():
      return jsonify(error="Onroad camera unavailable."), 409

    lens = request.args.get("camera", "road")
    if lens == "wide":
      return response(lambda: wide_packets(onroad_camera))
    if lens != "road":
      abort(400)
    apex = negotiate()
    overlay = request.headers.get("X-Road-Overlay") == "1"

    def stream():
      video = packets(msgq.sub_sock("qRoadEncodeData", timeout=300), onroad_camera,
                         startup_timeout=4, check_interval=.1, apex=apex)
      yield from synchronized_packets(video) if overlay else video
    return response(stream)

  @app.post("/road/live")
  def preview():
    import msgq
    if not preview_ready(parked):
      return jsonify(error="Check offroad status and CPU temperature."), 409
    if subprocess.run(["pgrep", "-x", "camerad|encoderd"], stdout=subprocess.DEVNULL).returncode != 1:
      return jsonify(error="Camera already in use."), 409

    apex = negotiate()
    def stream():
      if not parked():
        return
      with road_processes() as children:
        def keep_running():
          return all(child.poll() is None for child in children) and preview_ready(parked)
        yield from packets(msgq.sub_sock("qRoadEncodeData", timeout=300), keep_running,
                           startup_timeout=4, check_interval=.25, apex=apex)
    return response(stream)


def register(app, address, paired):
  def authorize():
    if request.headers.get('Origin') != f'https://{address}:8443' or not paired():
      abort(403)

  @app.get('/replay')
  def replay_page():
    return render_template('replay.html', paired=paired())

  @app.get('/replay/<int:drive>/<name>')
  def replay_data(drive, name):
    if not paired():
      abort(403)
    if drive not in (1, 2) or not (name in ('drive.mp4', 'trace.json') or
                                    (name.endswith('.jpg') and name[:-4].isdigit())):
      abort(404)
    path = REPLAYS/str(drive)/name
    if not path.is_file():
      abort(404)
    return send_file(path, conditional=True)

  @app.post('/road/live')
  def live():
    authorize()
    def stream():
      import msgq
      if not stream_lock.acquire(blocking=False):
        return
      try:
        yield from packets(msgq.sub_sock('qRoadEncodeData', timeout=2000), paired)
      finally:
        stream_lock.release()
    return Response(stream_with_context(stream()), mimetype='application/octet-stream')

  @app.post('/road/standby')
  def standby():
    authorize()
    from openpilot.common.params import Params
    p = Params()
    shared = Params('/dev/shm/params')
    data = request.get_json(silent=True)
    if data != {}:
      if not isinstance(data, dict) or set(data) != {'enabled'} or type(data['enabled']) is not bool:
        abort(400)
      if not p.get_bool('IsOffroad') or p.get_bool('IsOnroad') or shared.get_bool('IsOnroad'):
        return jsonify(error='Change standby while offroad.'), 409
      if data['enabled'] and (not p.get_bool('QOLVisuals') or (p.get_bool('TuningLevelConfirmed') and p.get_int('TuningLevel') < 2)):
        return jsonify(error='Enable quality-of-life visuals and tuning level 2 or higher first.'),409
      p.put_bool('StandbyMode', data['enabled'])
      shared.put_bool('FrogPilotTogglesUpdated', True)
    return jsonify(enabled=p.get_bool('StandbyMode'))
