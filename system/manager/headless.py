"""Screenless offroad supervisor for Fleet Manager and diagnostics."""
import argparse
import os
import secrets
import signal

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
  return method == "POST" and (path in SETTINGS or path == "/road/live") and origin == host


def offroad(params, shared):
  return (params.get("IsOnroad") == b"0" and params.get("IsOffroad") == b"1" and
          not params.get_bool("IsEngaged") and not shared.get_bool("IsOnroad"))


def configure(app, parked):
  from flask import jsonify, request
  from openpilot.selfdrive.frogpilot.fleetmanager.road_view import register_preview

  app.secret_key = secrets.token_hex(32)
  app.config["RAGEPILOT_SCREENLESS"] = True
  register_preview(app, parked)

  @app.before_request
  def check_request():
    if request.host.partition(":")[0] not in ("127.0.0.1", "localhost"):
      return jsonify(error="Use the local SSH tunnel."), 403
    if not allowed(request.method, request.path, request.headers.get("Origin"), request.host_url.rstrip("/")):
      return jsonify(error="Unavailable in screenless mode."), 403
    if not parked():
      return jsonify(error="Confirmed offroad state required."), 409

  @app.after_request
  def describe_mode(response):
    if response.status_code == 200 and request.path in ("/ragepilot/controls", "/ragepilot/health", "/ragepilot/models"):
      data = response.get_json()
      data.update(screenless=True, agnos=os.environ["AGNOS_VERSION"])
      response.set_data(app.json.dumps(data))
    return response


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("mode", choices=("headless", "check-headless"))
  args = parser.parse_args()
  from werkzeug.serving import make_server
  from openpilot.selfdrive.frogpilot.fleetmanager.fleet_manager import app, fleet
  from openpilot.system.manager.process_config import managed_processes

  def parked():
    return offroad(fleet.params, fleet.params_memory)

  def check():
    if not parked():
      raise RuntimeError("Screenless mode requires confirmed offroad state")

  check()
  configure(app, parked)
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
  diagnostics.start()
  try:
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    with make_server("127.0.0.1", 8082, app, threaded=True) as server:
      server.timeout = 1
      print("Screenless RagePilot on 127.0.0.1:8082")
      while not stopped:
        check()
        if not diagnostics.proc.is_alive():
          raise RuntimeError("Screenless diagnostics exited")
        server.handle_request()
  finally:
    diagnostics.stop()


if __name__ == "__main__":
  main()
