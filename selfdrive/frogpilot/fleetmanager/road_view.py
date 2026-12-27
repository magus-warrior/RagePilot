"""Local paired-phone access to the existing main road H.264 encoder."""
from pathlib import Path
import struct
import threading
import time

from flask import Response, abort, jsonify, render_template, request, send_file, stream_with_context

REPLAYS = Path('/data/ragepilot/drive-replay')
stream_lock = threading.Lock()


def packets(sock, paired):
  from cereal import log
  last = None
  checked = 0
  header = b''
  while True:
    if time.monotonic() >= checked:
      if not paired():
        return
      checked = time.monotonic()+1
    raw = sock.receive()
    if not raw:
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
      yield struct.pack('!IIB', len(data), idx.frameId, key) + data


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
