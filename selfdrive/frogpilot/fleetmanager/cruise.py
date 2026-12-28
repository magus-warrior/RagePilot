"""Pair one phone through the native Overview and authorize HTTPS MAX requests."""
import hashlib
import secrets
from threading import Lock
import time

from flask import jsonify, request
import requests

from openpilot.selfdrive.frogpilot.phone_cruise import exchange

COOKIE = '__Host-ragepilot-max'


def question(data):
  with requests.Session() as session:
    session.trust_env = False
    response = session.post('http://127.0.0.1:8082/hal/question', json=data, timeout=.8, allow_redirects=False)
    response.raise_for_status()
    return response.json()


def register(app, address, store):
  lock = Lock()
  pending = {}
  key = store / 'max-phone.sha256'

  def paired():
    value = request.cookies.get(COOKIE, '')
    try:
      return bool(value) and secrets.compare_digest(key.read_bytes(), hashlib.sha256(value.encode()).digest())
    except OSError:
      return False

  from openpilot.selfdrive.frogpilot.fleetmanager.dashcam import register as register_dashcam
  register_dashcam(app, address, paired)
  from openpilot.selfdrive.frogpilot.fleetmanager import drive_library
  def offroad():
    from openpilot.common.params import Params
    p = Params()
    return p.get_bool('IsOffroad') and not (p.get_bool('IsOnroad') or Params('/dev/shm/params').get_bool('IsOnroad'))
  drive_library.register(app, paired, offroad)
  from openpilot.selfdrive.frogpilot.fleetmanager import device_reboot
  device_reboot.register(app, paired)
  from openpilot.selfdrive.frogpilot.fleetmanager import navigation
  navigation.register(app, paired, offroad)
  from openpilot.selfdrive.frogpilot.window_control.voice import register as register_windows
  register_windows(app, paired)
  from openpilot.selfdrive.frogpilot.fleetmanager.road_view import register as register_road_view
  register_road_view(app, address, paired)

  @app.post('/ragepilot/cruise')
  def cruise():
    if request.headers.get('Origin') != f'https://{address}:8443' or not request.is_json:
      return jsonify(error='Open the HTTPS cockpit.'), 403
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
      return jsonify(error='Invalid request.'), 400
    with lock:
      try:
        if data == {'action':'pair'}:
          if pending.get('expires', 0) > time.monotonic():
            return jsonify(error='Pairing in progress. Retry in eight seconds.'), 409
          ident = secrets.token_hex(16)
          if not question(dict(id=ident, pair=True)).get('active'):
            return jsonify(error='Pair while offroad with Overview open.'), 409
          pending.update(id=ident, expires=time.monotonic()+8, token=secrets.token_hex(32))
          return jsonify(code=ident[:4], token=pending['token'])
        if set(data) == {'token'}:
          if pending.get('expires', 0) <= time.monotonic() or data['token'] != pending['token']:
            return jsonify(error='Pairing expired.'), 403
          result = question(dict(id=pending['id']))
          if result.get('active') and result.get('answer') is None:
            return jsonify(waiting=True)
          ident = pending.pop('id')
          pending.clear()
          question(dict(id=ident, clear=True))
          if result.get('answer') is not True:
            return jsonify(error='Pairing declined or expired.'), 403
          token = secrets.token_hex(32)
          temp = key.with_suffix('.tmp')
          temp.write_bytes(hashlib.sha256(token.encode()).digest())
          temp.replace(key)
          response = jsonify(paired=True)
          response.set_cookie(COOKIE, token, secure=True, httponly=True, samesite='Strict', max_age=30*86400)
          return response
        if not paired():
          return jsonify(paired=False)
        if data == {'action':'forget'}:
          key.unlink(missing_ok=True)
          response = jsonify(paired=False)
          response.delete_cookie(COOKIE, secure=True, httponly=True, samesite='Strict')
          return response
        if data == {'action':'choices'}:
          try:
            state = exchange()
          except OSError:
            return jsonify(paired=True, available=False)
          return jsonify(paired=True, available=state['ticket'] != '0', **state)
        if (set(data) != {'ticket','speed','unit'} or type(data['speed']) is not int or not 0 < data['speed'] <= 145
            or data['unit'] not in ('mph','km/h') or not isinstance(data['ticket'], str) or not data['ticket'].isascii()
            or not data['ticket'].isdigit() or not 0 < int(data['ticket']) < 2**64):
          return jsonify(error='Invalid cruise request.'), 400
        target = round(data['speed'] * (1.609344 if data['unit']=='mph' else 1.), 1)
        result = exchange(int(data['ticket']), target)
        if result['ticket'] != data['ticket']:
          return jsonify(error='MAX unchanged. Check the current speed and reopen Cruise.'), 409
        return jsonify(paired=True, applied=True, current=result['current'])
      except (OSError, ValueError):
        return jsonify(error='Could not verify the request. Check the device.'), 503
