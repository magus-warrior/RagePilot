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


def camera_ready(state, now):
  return (state.get("manager") is True and state.get("ignition") is True and state.get("started") is True and
          state.get("encoding") is True and 0 <= now - state.get("checked", -2) < 1)


def configure(app, parked, status=None, phone=None):
  from openpilot.system.manager.screenless_controls import COOKIE, MODELS, CONTROLS
  from flask import jsonify, request
  from openpilot.system.manager.screenless_wifi import DISPLAY_KEYS
  from openpilot.selfdrive.frogpilot.fleetmanager.road_view import register_preview

  app.secret_key = secrets.token_hex(32)
  app.config["RAGEPILOT_SCREENLESS"] = True

  def onroad_camera():
    return status is not None and status().get("camera") is True

  register_preview(app, parked, onroad_camera)

  @app.before_request
  def check_request():
    if request.environ.get('ragepilot.wifi'):
      read = request.method in ('GET', 'HEAD') and (request.path in ('/', '/ragepilot/health') or request.path.startswith('/static/'))
      camera = request.method == 'POST' and request.path in ('/road/live', '/road/drive')
      if phone and request.method in ('GET', 'HEAD') and request.path == '/hal/status':
        return None
      if phone and request.path in (MODELS, CONTROLS, '/ragepilot/phone', '/ragepilot/model-reboot'):
        if request.method == 'POST':
          if (request.headers.get('Origin') != request.host_url.rstrip('/') or not request.is_json or
              not request.content_length or request.content_length > 512):
            return jsonify(error='Use the HTTPS cockpit.'), 403
        elif request.method != 'GET':
          return jsonify(error='Unsupported request.'), 403
        paired = phone.paired(request.cookies.get(COOKIE))
        if request.path == '/ragepilot/phone' and request.method == 'POST':
          if paired:
            return jsonify(paired=True)
          token = phone.claim(request.remote_addr)
          response = jsonify(paired=bool(token))
          if token:
            response.set_cookie(COOKIE, token, secure=True, httponly=True, samesite='Strict', max_age=30*86400)
          return response
        if not paired or request.path == '/ragepilot/phone':
          return jsonify(error='This browser is display only. Open the paired phone.'), 403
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
    latest.update(quiet=quiet, missing=missing, ignition=ignition, started=device, checked=now, alert=alert,
                  manager=fresh("managerState", 2), encoding=encoding)

    phone.tick()

  def cruise_off():
    return (latest.get('manager') is True and latest.get('quiet') is True and latest.get('started') is True and
            latest.get('ignition') is True and 0 <= time.monotonic() - latest['checked'] < .4)

  def status():
    return dict(observer=True, cruise_off=cruise_off(), camera=camera_ready(latest, time.monotonic()), stopped=latest.get("missing", []), ignition=latest.get("ignition"), started=latest.get("started"),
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
  phone = PhoneSettings(fleet, parked, cruise_off) if observing else None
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
