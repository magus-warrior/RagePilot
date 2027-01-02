"""Local screenless cockpit for parked setup and passive drive telemetry."""
import argparse
import os
import secrets
import signal
import time

# Keep writes limited to the existing preference and model handlers. They
# validate each setting and recheck road state before saving.
SETTINGS = frozenset(("/tools", "/mapbox_token", "/ragepilot", "/ragepilot/driving-preferences",
                      "/ragepilot/controls", "/ragepilot/models"))
PAGES = SETTINGS | {"/", "/diagnostics", "/ragepilot/health", "/ragepilot/trips", "/hal", "/hal/status",
                    "/footage", "/preserved", "/screenrecords", "/error_logs", "/about", "/tools/controller"}
PREFIXES = ("/static/", "/ragepilot/trips/", "/footage/", "/preserved/", "/screenrecords/", "/error_logs/")


def allowed(method, path, origin, host):
  if method in ("GET", "HEAD"):
    return path in PAGES or path.startswith(PREFIXES)
  return method == "POST" and (path in SETTINGS or path in ("/road/live", "/road/drive")) and origin == host


def offroad(params, shared):
  return (params.get("IsOnroad") == b"0" and params.get("IsOffroad") == b"1" and
          not params.get_bool("IsEngaged") and not shared.get_bool("IsOnroad"))


def cruise_readback(cs, cc, controls, fresh):
  import math
  if not (fresh and cs.canValid and cs._has('cruiseState') and cs.cruiseState.available and
          cs.cruiseState.enabled and controls.enabled and cc.longActive):
    return None
  stock, maximum = cs.cruiseState.speed * 3.6, controls.vCruise
  if not all(math.isfinite(x) and 0 < x <= 145.01 for x in (stock, maximum)):
    return None
  return dict(stock_kph=round(stock, 2), max_kph=round(maximum, 2))


def camera_ready(state, now):
  return (state.get("manager") is True and state.get("ignition") is True and state.get("started") is True and
          state.get("encoding") is True and 0 <= now - state.get("checked", -2) < 1)


def configure(app, parked, status=None, phone=None):
  from openpilot.selfdrive.frogpilot.controls.lib import limit_review
  from openpilot.system.manager.screenless_controls import COOKIE, MODELS, CONTROLS
  from flask import jsonify, request
  from openpilot.system.manager.screenless_wifi import DISPLAY_KEYS
  from openpilot.selfdrive.frogpilot.fleetmanager.road_view import register_preview

  app.secret_key = secrets.token_hex(32)
  app.config["RAGEPILOT_SCREENLESS"] = True

  def onroad_camera():
    return status is not None and status().get("camera") is True

  def authorized():
    return request.environ.get('ragepilot.network_access') is True or phone.paired(request.cookies.get(COOKIE))

  def apex_access():
    if not request.environ.get('ragepilot.wifi') or request.environ.get('ragepilot.network_access') is True:
      return lambda: True
    token = request.cookies.get(COOKIE)
    return lambda: bool(phone and phone.paired(token))

  register_preview(app, parked, onroad_camera, apex_access)
  if phone:
    from openpilot.selfdrive.frogpilot.window_control.voice import register as register_windows
    register_windows(app, authorized)
    from openpilot.selfdrive.frogpilot.fleetmanager import drive_library, device_reboot
    device_reboot.register(app, lambda: status is not None and status().get('observer') is False
                           and authorized())
    drive_library.register(app, authorized, parked)
    from openpilot.selfdrive.frogpilot.fleetmanager import navigation
    navigation.register(app, authorized, parked)

  @app.before_request
  def check_request():
    if request.endpoint == 'clock' and request.method == 'HEAD':
      if not request.environ.get('ragepilot.wifi') and request.host.partition(':')[0] not in ('127.0.0.1', 'localhost'):
        return jsonify(error='Local only.'), 403
      return None
    if request.environ.get('ragepilot.wifi'):
      if request.endpoint == 'cockpit_navigation':
        return None  # The endpoint validates access and origin on every write.
      if request.endpoint == 'device_reboot' and request.method == 'POST':
        return None  # This endpoint checks access, origin and one-time confirmation.
      if request.path in ('/hal/windows', '/vehicle-controls') or request.path.startswith('/api/vehicle/'):
        if not phone or not status or status().get('observer') or not authorized():
          return jsonify(error='Use the paired phone.'), 403
        if request.method == 'POST' and request.headers.get('Origin') != request.host_url.rstrip('/'):
          return jsonify(error='Same origin required.'), 403
        return None
      # Only these registered, read-only endpoints. Each checks access and
      # fresh ignition-off status before accessing a recording.
      if request.method in ('GET', 'HEAD') and request.endpoint in ('drive_list', 'drive_trace', 'drive_video'):
        return None
      read = request.method in ('GET', 'HEAD') and (request.path in ('/', '/ragepilot/health') or request.path.startswith('/static/'))
      camera = request.method == 'POST' and request.path in ('/road/live', '/road/drive')
      if phone and request.method in ('GET', 'HEAD') and request.path == '/hal/status':
        return None
      if phone and request.path in (MODELS, CONTROLS, '/ragepilot/phone', '/ragepilot/model-reboot', '/ragepilot/limit-review', '/ragepilot/cruise'):
        if request.method == 'POST':
          if (request.headers.get('Origin') != request.host_url.rstrip('/') or not request.is_json or
              not request.content_length or request.content_length > 512):
            return jsonify(error='Use the HTTPS cockpit.'), 403
        elif request.method != 'GET':
          return jsonify(error='Unsupported request.'), 403
        access = authorized()
        if request.path == '/ragepilot/phone' and request.method == 'POST':
          if request.environ.get('ragepilot.network_access') is True:
            return jsonify(network_access=True)
          if access:
            return jsonify(paired=True)
          token = phone.claim(request.remote_addr)
          response = jsonify(paired=bool(token))
          if token:
            response.set_cookie(COOKIE, token, secure=True, httponly=True, samesite='Strict', max_age=30*86400)
          return response
        # In optional pairing mode a remembered phone still has read-only settings.
        if not access and request.method == 'GET' and request.path in (MODELS, CONTROLS) and phone.recognized(request.remote_addr):
          data = phone.handle(request.path).get_json()
          data.update(recognized=True, writable=False, live=False, staging=False, model_reboot=False,
                      notice='Recognized phone · Open your paired browser to make changes.')
          return jsonify(data)
        if not access or request.path == '/ragepilot/phone':
          return jsonify(error='This browser is display only. Open the paired phone.'), 403
        if request.path == '/ragepilot/cruise':
          if status and status().get('observer'):
            return jsonify(error='Display only.'), 403
          from openpilot.selfdrive.frogpilot.fleetmanager.cruise import max_request
          data = request.get_json(silent=True) if request.method == 'POST' else None
          if not isinstance(data, dict) or (data != {'action':'choices'} and set(data) != {'ticket','unit','speed'}):
            return jsonify(error='Invalid MAX request.'), 400
          with phone.lock:
            live = status() if status else {}
            if live.get('observer') or not (live.get('started') and live.get('ignition') and live.get('manager') and live.get('cruise_targets')):
              return jsonify(error='MAX requires active Camry cruise and fresh driving data.'), 409
            try:
              return max_request(data)
            except (OSError, ValueError):
              return jsonify(error='MAX unavailable. Check the device.'), 503
        if request.path == '/ragepilot/limit-review':
          data = request.get_json(silent=True) if request.method == 'POST' else None
          if not isinstance(data, dict) or set(data) != {'id', 'choice'}:
            return jsonify(error='Choose a current sign.'), 400
          live = status() if status else {}
          if not (live.get('started') and live.get('ignition') and live.get('manager') and
                  limit_review.respond(data['id'], data['choice'])):
            return jsonify(error='Sign expired or already answered.'), 409
          return jsonify(received=True)
        if request.path == '/ragepilot/model-reboot':
          if request.method == 'POST':
            data = request.get_json(silent=True)
            if not isinstance(data, dict) or not (set(data) == {'model'} and isinstance(data['model'], str) or
                                                  set(data) == {'cancel'} and data['cancel'] is True):
              return jsonify(error='Choose a model or cancel.'), 400
          return None  # Fleet Manager's existing two-minute model reboot coordinator.
        if request.method == 'GET':
          return phone.handle(request.path)
        data = request.get_json(silent=True)
        if not isinstance(data, dict):
          return jsonify(error='Choose one setting.'), 400
        return phone.handle(request.path, data)
      if not (read or camera):
        return jsonify(error="Display only."), 403
    elif request.host.partition(":")[0] not in ("127.0.0.1", "localhost"):
      return jsonify(error="Use the local SSH tunnel."), 403
    if not allowed(request.method, request.path, request.headers.get("Origin"), request.host_url.rstrip("/")):
      return jsonify(error="Unavailable in screenless mode."), 403
    if request.path == "/road/drive":
      if not onroad_camera():
        return jsonify(error="Waiting for the onroad encoder."), 409
      return None
    if not parked():
      if status is not None and request.method in ("GET", "HEAD") and (
          request.path in ("/", "/ragepilot/health", "/ragepilot/controls", "/ragepilot/models") or
          request.path.startswith("/static/")):
        return None
      return jsonify(error="Confirmed offroad state required."), 409

  @app.after_request
  def describe_mode(response):
    wifi = request.environ.get('ragepilot.wifi')
    if wifi:
      response.headers['Cache-Control'] = 'no-store'
      response.headers['Permissions-Policy'] = 'microphone=(self), camera=()'
      response.headers['X-Frame-Options'] = 'DENY'
      response.headers['Cross-Origin-Resource-Policy'] = 'same-origin'
      if response.status_code >= 500:
        response.set_data("Display unavailable.")
    if wifi and request.path in (MODELS, CONTROLS):
      return response
    if response.status_code == 200 and request.path in ("/ragepilot/controls", "/ragepilot/health", "/ragepilot/models"):
      data = response.get_json()
      if wifi:
        data = {k: v for k, v in data.items() if k in DISPLAY_KEYS}
      data.update(screenless=True, agnos=os.environ["AGNOS_VERSION"])
      if status is not None:
        data.update(status())
        if (wifi and phone and request.path == '/ragepilot/health' and data.get('fresh') and data.get('started')
            and data.get('ignition') and data.get('manager') and authorized()):
          data['limit_review'] = limit_review.current()
        if wifi or not parked():
          data["writable"] = False
      response.set_data(app.json.dumps(data))
    return response


def verified_offroad(state, now):
  return (state.get("manager") is True and state.get("ignition") is False and state.get("started") is False and
          0 <= now - state.get("checked", -2) < 1)


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("mode", choices=("headless", "check-headless", "serve"))
  args = parser.parse_args()
  from werkzeug.serving import make_server
  from openpilot.selfdrive.frogpilot.fleetmanager.fleet_manager import app, fleet
  from openpilot.system.manager.process_config import managed_processes

  observing = args.mode == "serve"
  latest = {}
  if observing:
    import cereal.messaging as messaging
    from openpilot.system.manager.screenless_controls import PhoneSettings
    sm = messaging.SubMaster(["pandaStates", "deviceState", "controlsState", "managerState", "carState", "carControl"], frequency=5)

  def monitor():
    sm.update(0)
    now = time.monotonic()

    def fresh(service, age):
      return sm.valid[service] and 0 <= now - sm.logMonoTime[service] * 1e-9 <= age

    pandas = sm["pandaStates"]
    ignition = any(p.ignitionLine or p.ignitionCan for p in pandas) if fresh("pandaStates", 1) and len(pandas) else None
    device = sm["deviceState"].started if fresh("deviceState", 2) else None
    controls = sm["controlsState"]
    alert = " ".join((controls.alertText1, controls.alertText2)).strip() if fresh("controlsState", .5) else ""
    required = {p.name: p.running for p in sm["managerState"].processes if p.shouldBeRunning}
    missing = [name for name, running in required.items() if not running]
    encoding = bool(required.get("camerad") and required.get("encoderd"))
    cs, cc = sm['carState'], sm['carControl']
    quiet = (fresh('carState', .35) and fresh('carControl', .35) and fresh('controlsState', .35) and cs.canValid and
             cs._has('cruiseState') and not cs.cruiseState.enabled and not cs.cruiseState.available and
             not (cc.enabled or cc.latActive or cc.longActive or controls.enabled))
    # A cancel is enough here. Always-On Lateral may keep steering with cruise disengaged.
    disengaged = (fresh('carState', .35) and fresh('carControl', .35) and fresh('controlsState', .35) and cs.canValid and
                  cs._has('cruiseState') and not cs.cruiseState.enabled and
                  not (cc.enabled or cc.longActive or controls.enabled))
    targets = cruise_readback(cs, cc, controls, fresh('carState', .25) and fresh('carControl', .25) and fresh('controlsState', .25))
    latest.update(cruise_targets=targets, quiet=quiet, disengaged=disengaged, steering=bool(cc.latActive), missing=missing, ignition=ignition, started=device, checked=now, alert=alert,
                  sound=controls.alertSound.raw if fresh("controlsState", .35) else 0,
                  manager=fresh("managerState", 2), encoding=encoding)

    phone.tick()

  def cruise_off():
    return (latest.get('manager') is True and latest.get('quiet') is True and latest.get('started') is True and
            latest.get('ignition') is True and 0 <= time.monotonic() - latest['checked'] < .4)

  def idle():
    ready = latest.get('disengaged') is True and 0 <= time.monotonic() - latest['checked'] < .4
    return ready, ready and latest['steering'] is False

  def status():
    return dict(observer=os.getenv("RAGEPILOT_OBSERVER") == "1", cruise_off=cruise_off(), camera=camera_ready(latest, time.monotonic()), stopped=latest.get("missing", []), ignition=latest.get("ignition"), started=latest.get("started"),
                cruise_targets=latest.get('cruise_targets') if 0 <= time.monotonic() - latest.get('checked', 0) < .3 else None,
                sound=latest.get("sound", 0) if 0 <= time.monotonic() - latest.get("checked", 0) < .4 else 0,
                manager=latest.get("manager", False), alert=latest.get("alert", ""))

  def parked():
    if observing and not verified_offroad(latest, time.monotonic()):
      return False
    return offroad(fleet.params, fleet.params_memory)

  def check():
    if not parked():
      raise RuntimeError("Screenless mode requires confirmed offroad state")

  if not observing:
    check()
  phone = PhoneSettings(fleet, parked, cruise_off, idle=idle) if observing else None
  configure(app, parked, status if observing else None, phone)
  diagnostics = managed_processes["toad_diagnostics"]
  diagnostics.prepare()
  if args.mode == "check-headless":
    with app.test_client() as client:
      if client.get("/").status_code != 200 or client.post("/ragepilot/controls").status_code != 403:
        raise RuntimeError("Cockpit or cross-origin protection probe failed")
    print("Headless imports and cockpit checks OK")
    return

  stopped = False

  def stop(*_):
    nonlocal stopped
    stopped = True

  os.environ["RAGEPILOT_SCREENLESS_STATS"] = "1"
  if not observing:
    diagnostics.start()
  try:
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    with make_server("127.0.0.1", 8082, app, threaded=True) as server:
      if observing:
        from threading import Thread
        from openpilot.system.manager.screenless_wifi import serve
        Thread(target=serve, args=(app,), daemon=True, name="wifi-display").start()
      server.timeout = .2 if observing else 1
      print("Screenless RagePilot on 127.0.0.1:8082")
      while not stopped:
        if observing:
          monitor()
        else:
          check()
        if not observing and not diagnostics.proc.is_alive():
          raise RuntimeError("Screenless diagnostics exited")
        server.handle_request()
  finally:
    if not observing:
      diagnostics.stop()


if __name__ == "__main__":
  main()
