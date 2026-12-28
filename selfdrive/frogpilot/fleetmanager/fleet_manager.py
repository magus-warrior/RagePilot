#!/usr/bin/env python3
# otisserv - Copyright (c) 2019-, Rick Lan, dragonpilot community, and a number of other of contributors.
# Fleet Manager - [actuallylemoncurd](https://github.com/actuallylemoncurd), [AlexandreSato](https://github.com/alexandreSato), [ntegan1](https://github.com/ntegan1), [royjr](https://github.com/royjr), and [sunnyhaibin] (https://github.com/sunnypilot)
# Almost everything else - ChatGPT
# dirty PR pusher - mike8643
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.
import os
import requests
import secrets
import traceback

import openpilot.selfdrive.frogpilot.fleetmanager.helpers as fleet

from flask import Flask, Response, jsonify, redirect, render_template, request, send_from_directory, session, url_for
from pathlib import Path
from requests.exceptions import ConnectionError

from openpilot.common.realtime import set_core_affinity
from openpilot.common.swaglog import cloudlog
from openpilot.system.hardware.hw import Paths
from openpilot.selfdrive.navd.helpers import DIRECTIONS_DIR

app = Flask(__name__)
from openpilot.selfdrive.frogpilot.window_control.web import register as register_vehicle_controls
register_vehicle_controls(app)
from openpilot.selfdrive.frogpilot.fleetmanager.hal import cruise_units, register as register_hal
register_hal(app, lambda: fleet._get_ragepilot_road_state()['offroad_confirmed'])

@app.route("/")
def home_page():
  return Response(render_template("index.html"), headers={"Cache-Control": "no-store"})

@app.errorhandler(500)
def internal_error(exception):
  print('500 error caught')
  tberror = traceback.format_exc()
  return render_template("error.html", error=tberror)

@app.route("/footage/full/<cameratype>/<route>")
def full(cameratype, route):
  chunk_size = 1024 * 512  # 5KiB
  file_name = cameratype + (".ts" if cameratype == "qcamera" else ".hevc")
  vidlist = "|".join(Paths.log_root() + "/" + segment + "/" + file_name for segment in fleet.segments_in_route(route))

  def generate_buffered_stream():
    with fleet.ffmpeg_mp4_concat_wrap_process_builder(vidlist, cameratype, chunk_size) as process:
      for chunk in iter(lambda: process.stdout.read(chunk_size), b""):
        yield bytes(chunk)
  return Response(generate_buffered_stream(), status=200, mimetype='video/mp4')


@app.route("/footage/<cameratype>/<segment>")
def fcamera(cameratype, segment):
  if not fleet.is_valid_segment(segment):
    return render_template("error.html", error="invalid segment")
  file_name = Paths.log_root() + "/" + segment + "/" + cameratype + (".ts" if cameratype == "qcamera" else ".hevc")
  return Response(fleet.ffmpeg_mp4_wrap_process_builder(file_name).stdout.read(), status=200, mimetype='video/mp4')


@app.route("/footage/<route>")
def route(route):
  if len(route) != 20:
    return render_template("error.html", error="route not found")

  if str(request.query_string) == "b''":
    query_segment = str("0")
    query_type = "fcamera"
  else:
    query_segment = (str(request.query_string).split(","))[0][2:]
    query_type = (str(request.query_string).split(","))[1][:-1]

  links = ""
  segments = ""
  for segment in fleet.segments_in_route(route):
    links += "<a href='"+route+"?"+segment.split("--")[2]+","+query_type+"'>"+segment+"</a><br>"
    segments += "'"+segment+"',"
  return render_template("route.html", route=route, query_type=query_type, links=links, segments=segments, query_segment=query_segment)


@app.route("/footage/")
@app.route("/footage")
def footage():
  route_paths = fleet.all_routes()
  gifs = []
  for route_path in route_paths:
    input_path = Paths.log_root() + route_path + "--0/qcamera.ts"
    output_path = Paths.log_root() + route_path + "--0/preview.gif"
    fleet.video_to_img(input_path, output_path)
    gif_path = route_path + "--0/preview.gif"
    gifs.append(gif_path)
  zipped = zip(route_paths, gifs)
  return render_template("footage.html", zipped=zipped)

@app.route("/preserved/")
@app.route("/preserved")
def preserved():
  query_type = "qcamera"
  route_paths = []
  gifs = []
  segments = fleet.preserved_routes()
  for segment in segments:
    input_path = Paths.log_root() + segment + "/qcamera.ts"
    output_path = Paths.log_root() + segment + "/preview.gif"
    fleet.video_to_img(input_path, output_path)
    split_segment = segment.split("--")
    route_paths.append(f"{split_segment[0]}--{split_segment[1]}?{split_segment[2]},{query_type}")
    gif_path = segment + "/preview.gif"
    gifs.append(gif_path)

  zipped = zip(route_paths, gifs, segments)
  return render_template("preserved.html", zipped=zipped)

@app.route("/screenrecords/")
@app.route("/screenrecords")
def screenrecords():
  rows = fleet.list_file(fleet.SCREENRECORD_PATH)
  if not rows:
    return render_template("error.html", error="no screenrecords found at:<br><br>" + fleet.SCREENRECORD_PATH)
  return render_template("screenrecords.html", rows=rows, clip=rows[0])


@app.route("/screenrecords/<clip>")
def screenrecord(clip):
  return render_template("screenrecords.html", rows=fleet.list_files(fleet.SCREENRECORD_PATH), clip=clip)


@app.route("/screenrecords/play/pipe/<file>")
def videoscreenrecord(file):
  file_name = fleet.SCREENRECORD_PATH + file
  return Response(fleet.ffplay_mp4_wrap_process_builder(file_name).stdout.read(), status=200, mimetype='video/mp4')


@app.route("/screenrecords/download/<clip>")
def download_file(clip):
  return send_from_directory(fleet.SCREENRECORD_PATH, clip, as_attachment=True)


@app.route("/about")
def about():
  return render_template("about.html")


@app.route("/error_logs")
def error_logs():
  rows = fleet.list_file(fleet.ERROR_LOGS_PATH)
  if not rows:
    return render_template("error.html", error=f"no error logs found at:<br><br>{fleet.ERROR_LOGS_PATH}")
  return render_template("error_logs.html", rows=rows)


@app.route("/error_logs/<file_name>")
def open_error_log(file_name):
  f = open(Path(fleet.ERROR_LOGS_PATH) / file_name)
  error = f.read()
  return render_template("error_log.html", file_name=file_name, file_content=error)

@app.route("/addr_input", methods=['GET', 'POST'])
def addr_input():
  preload = fleet.preload_favs()
  search_input = fleet.get_search_input()
  if request.method == 'POST':
    try:
      label = request.form.get("fav_val")
      favorite = next((d for d in fleet.saved_destinations() if label and d.get("label") == label), None)
      if favorite:
        results = [fleet.destination(favorite.get("latitude"), favorite.get("longitude"), favorite.get("place_name"))]
      else:
        results = fleet.search_destinations(request.form.get("addr_val"))
      if len(results) == 1:
        place = results[0]
        return redirect(url_for('nav_confirmation', addr=place["place_name"], lon=place["longitude"], lat=place["latitude"]))
      return render_template("addr.html", results=results, home=preload[0], work=preload[1], fav1=preload[2], fav2=preload[3], fav3=preload[4])
    except ValueError as e:
      return render_template("addr.html", search_error=str(e), home=preload[0], work=preload[1], fav1=preload[2], fav2=preload[3], fav3=preload[4]), 400

  if search_input == 1:
    amap_key, amap_key_2 = fleet.get_amap_key()
    if not amap_key or not amap_key_2:
      return redirect(url_for('amap_key_input'))
    return redirect(url_for('amap_addr_input'))

  if search_input == 2:
    gmap_key = fleet.get_gmap_key()
    lon, lat = fleet.get_last_lon_lat()

    if not gmap_key:
      return redirect(url_for('gmap_key_input'))
    return render_template("addr.html", gmap_key=gmap_key, lon=lon, lat=lat, home=preload[0], work=preload[1], fav1=preload[2], fav2=preload[3], fav3=preload[4])

  if fleet.get_nav_active():
    return render_template("nonprime.html", gmap_key=None, lon=None, lat=None, home=preload[0], work=preload[1], fav1=preload[2], fav2=preload[3], fav3=preload[4])

  return render_template("addr.html", gmap_key=None, lon=None, lat=None, home=preload[0], work=preload[1], fav1=preload[2], fav2=preload[3], fav3=preload[4])

@app.post("/navigation/search")
def navigation_search():
  payload = request.get_json(silent=True)
  try:
    results = fleet.search_destinations(payload.get("query") if isinstance(payload, dict) else None)
  except ValueError as e:
    return jsonify(error=str(e)), 400
  return jsonify(results=results)

@app.route("/nav_confirmation", methods=['GET', 'POST'])
def nav_confirmation():
  token = fleet.get_public_token()
  lon = request.args.get('lon')
  lat = request.args.get('lat')
  addr = request.args.get('addr')
  if request.method == 'POST':
    postvars = request.form.to_dict()
    try:
      fleet.nav_confirmed(postvars)
    except ValueError as e:
      return render_template("addr.html", search_error=str(e)), 400
    return redirect(url_for('addr_input'))
  else:
    return render_template("nav_confirmation.html", addr=addr, lon=lon, lat=lat, token=token)

@app.route("/public_token_input", methods=['GET', 'POST'])
@app.route("/app_token_input", methods=['GET', 'POST'])
def legacy_mapbox_key():
  if request.method == 'POST':
    try:
      fleet.save_mapbox_keys(request.form.get("pk_token_val"), request.form.get("sk_token_val"))
    except ValueError as e:
      return render_tools(message=str(e), error=True, edit_keys=True), 400
    return redirect(url_for('addr_input'), code=303)
  return redirect(url_for("tools_route", edit="keys", _anchor="edit-keys"))

@app.route("/gmap_key_input", methods=['GET', 'POST'])
def gmap_key_input():
  if request.method == 'POST':
    postvars = request.form.to_dict()
    fleet.gmap_key_input(postvars)
    return redirect(url_for('addr_input'))
  else:
    return render_template("gmap_key_input.html")

@app.route("/amap_key_input", methods=['GET', 'POST'])
def amap_key_input():
  if request.method == 'POST':
    postvars = request.form.to_dict()
    fleet.amap_key_input(postvars)
    return redirect(url_for('amap_addr_input'))
  else:
    return render_template("amap_key_input.html")

@app.route("/amap_addr_input", methods=['GET', 'POST'])
def amap_addr_input():
  if request.method == 'POST':
    postvars = request.form.to_dict()
    try:
      fleet.nav_confirmed(postvars, amap=True)
    except ValueError as e:
      return render_template("addr.html", search_error=str(e)), 400
    return redirect(url_for('amap_addr_input'))
  else:
    lon, lat = fleet.get_last_lon_lat()
    amap_key, amap_key_2 = fleet.get_amap_key()
    return render_template("amap_addr_input.html", lon=lon, lat=lat, amap_key=amap_key, amap_key_2=amap_key_2)

@app.route("/CurrentStep.json", methods=['GET'])
def find_CurrentStep():
  return send_from_directory(DIRECTIONS_DIR, "CurrentStep.json", max_age=0)

@app.route("/navdirections.json", methods=['GET'])
def find_nav_directions():
  return send_from_directory(DIRECTIONS_DIR, "navdirections.json", max_age=0)

@app.route("/locations", methods=['GET'])
def get_locations():
  data = fleet.get_locations()
  return Response(data, content_type="application/json")

@app.route("/set_destination", methods=['POST'])
def set_destination():
  try:
    fleet.set_destination(request.get_json(silent=True))
  except ValueError as e:
    return jsonify(success=False, error=str(e)), 400
  return jsonify(success=True)

@app.route("/navigation/<file_name>", methods=['GET'])
def find_navicon(file_name):
  directory = "/data/openpilot/selfdrive/assets/navigation/"
  return send_from_directory(directory, file_name, as_attachment=True)

@app.route("/previewgif/<path:file_path>", methods=['GET'])
def find_previewgif(file_path):
  directory = "/data/media/0/realdata/"
  return send_from_directory(directory, file_path, as_attachment=True)

@app.get('/hal')
def hal_page():
  response = Response(render_template('hal.html', cruise_units=cruise_units()))
  response.headers['Cache-Control'] = 'no-store'
  response.headers['Content-Security-Policy'] = "default-src 'self'; style-src 'unsafe-inline'; frame-ancestors 'none'; form-action 'none'; object-src 'none'"
  response.headers['Permissions-Policy'] = 'microphone=(self), camera=()'
  return response


@app.get('/hal/status')
def hal_status():
  import time
  from openpilot.selfdrive.frogpilot.diagnostics import HEALTH_KEY
  from openpilot.selfdrive.frogpilot.ragepilot import read_json_status
  catalog = fleet.get_ragepilot_models()
  health = read_json_status(HEALTH_KEY, fleet.params_memory)
  live = 0 <= time.time() - health.get('published_at_unix', 0) <= 5
  installed = {item['id']: item['name'] for item in catalog['models'] if item['installed']}
  saved = fleet.params.get('SpeedLimitController')
  response = jsonify(selected=installed.get(catalog['selected']), models=list(installed.values()),
                     speed_limit={b'1': True, b'0': False}.get(saved), fresh=live,
                     temp=health.get('max_cpu_temp_c') if live else None,
                     memory=health.get('memory_percent') if live else None,
                     free=health.get('free_space_percent') if live else None,
                     recording=health.get('recording') if live else None)
  response.headers['Cache-Control'] = 'no-store'
  return response


def render_tools(**context):
  response = Response(render_template("tools.html", keys=fleet.mapbox_key_status(), driving_settings=fleet.tools_driving_settings(),
                                      writable=fleet._get_ragepilot_road_state()["settings_writable"], **context))
  response.headers["Cache-Control"] = "no-store"
  return response

@app.route("/tools", methods=['GET', 'POST'])
def tools_route():
  if request.method == "POST":
    action = request.form.get("action")
    try:
      if action == "check":
        return render_tools(checks=fleet.check_mapbox_key())
      if action == "driving":
        fleet.update_tools_driving_setting(request.form.get("setting"), request.form.get("value"))
        return redirect(url_for("tools_route", _anchor="driving-settings"), code=303)
      if action != "save":
        raise ValueError("Choose a navigation key action.")
      fleet.save_mapbox_keys(request.form.get("public_token"), request.form.get("secret_token"))
    except ValueError as e:
      return render_tools(message=str(e), error=True, edit_keys=True), 400
    return redirect(url_for("tools_route", updated="1"), code=303)
  return render_tools(message="Keys updated." if request.args.get("updated") == "1" else "",
                      edit_keys=request.args.get("edit") == "keys")

@app.get("/tools/controller")
def controller_settings():
  return redirect(url_for("tools_route", _anchor="driving-settings"))

@app.route("/mapbox_token", methods=['GET', 'POST'])
def mapbox_token_route():
  if request.method == 'GET':
    response = jsonify(fleet.mapbox_key_status())
    response.headers["Cache-Control"] = "no-store"
    return response

  request_data = request.get_json(silent=True)
  if not isinstance(request_data, dict):
    return jsonify({"error": "Mapbox token request must be a JSON object."}), 400
  try:
    fleet.save_mapbox_keys(request_data.get("public_token"), request_data.get("secret_token"))
  except ValueError as error:
    return jsonify({"error": str(error)}), 400
  response = jsonify(**fleet.mapbox_key_status(), message="Mapbox token settings saved.")
  response.headers["Cache-Control"] = "no-store"
  return response

@app.route("/get_toggle_values", methods=['GET'])
def get_toggle_values_route():
  toggle_values = fleet.get_all_toggle_values()
  return jsonify(toggle_values)

@app.route('/ragepilot/controls', methods=['GET', 'POST'])
def cockpit_controls_route():
  change = None
  if request.method == 'POST':
    if request.headers.get('Origin') != request.host_url.rstrip('/') or not request.is_json:
      return jsonify(error='Use the local RagePilot page.'), 403
    change = request.get_json(silent=True)
    if change is None:
      return jsonify(error='Choose one control.'), 400
  try:
    response = jsonify(fleet.cockpit_controls(change))
    response.headers['Cache-Control'] = 'no-store'
    return response
  except ValueError as exc:
    return jsonify(error=str(exc)), 400


@app.route("/toadpilot/driving-preferences", methods=["POST"])
@app.route("/ragepilot/driving-preferences", methods=["POST"])
@app.route("/toadpilot", methods=['GET', 'POST'])
@app.route("/ragepilot", methods=['GET', 'POST'])
def ragepilot_route():
  try:
    if request.method == 'GET':
      response = jsonify(fleet.get_ragepilot_state())
      response.headers["Cache-Control"] = "no-store"
      return response

    request_data = request.get_json(silent=True)
    if not isinstance(request_data, dict):
      return jsonify({"error": "RAGEPILOT configuration must be a JSON object."}), 400

    save = fleet.set_driving_preferences if request.path.endswith("/driving-preferences") else fleet.set_ragepilot_config
    response = jsonify(save(request_data))
    response.headers["Cache-Control"] = "no-store"
    return response, 200
  except ValueError as error:
    return jsonify({"error": str(error)}), 400
  except Exception as error:
    return jsonify({"error": "Failed to access RAGEPILOT configuration.", "details": str(error)}), 500


@app.route('/toadpilot/models', methods=['GET', 'POST'])
@app.route('/ragepilot/models', methods=['GET', 'POST'])
def ragepilot_models_route():
  try:
    state = fleet.set_ragepilot_model(request.get_json(silent=True)) if request.method == 'POST' else fleet.get_ragepilot_models()
    response = jsonify(state)
    response.headers['Cache-Control'] = 'no-store'
    return response
  except ValueError as error:
    return jsonify(error=str(error)), 400


@app.route('/toadpilot/health')
@app.route('/ragepilot/health')
def ragepilot_health_route():
  import time
  from openpilot.selfdrive.frogpilot.diagnostics import HEALTH_KEY
  from openpilot.selfdrive.frogpilot.ragepilot import read_json_status
  state = read_json_status(HEALTH_KEY, fleet.params_memory)
  state.pop('_guidance', None)
  state.pop('_destination', None)
  age = time.time() - state.get('published_at_unix', 0)
  state['fresh'] = 0 <= age <= (1 if state.get('onroad') else 5)
  if not 0 <= age <= .5:
    state['cockpit'] = None
  cockpit = state.get('cockpit')
  if isinstance(cockpit, dict):
    # A repeated health response must never renew an expired steering indication.
    from openpilot.selfdrive.frogpilot.diagnostics import cockpit_steering, recovery_snapshot
    live = state.get('onroad') is True and 0 <= age < .5
    steering = recovery_snapshot(fleet.params_memory, time.time()) if live else None
    cockpit.update(cockpit_steering(steering, cockpit.get('lateral')))
  response = jsonify(state)
  response.headers['Cache-Control'] = 'no-store'
  return response


@app.route('/diagnostics')
def diagnostics_page():
  return render_template('diagnostics.html')


@app.route('/toadpilot/model-reboot', methods=['GET', 'POST'])
@app.route('/ragepilot/model-reboot', methods=['GET', 'POST'])
def model_reboot_route():
  from openpilot.selfdrive.frogpilot.model_reboot import coordinator
  if request.method == 'POST' and 'Origin' in request.headers and request.headers['Origin'] != request.host_url.rstrip('/'):
    return jsonify(error='Invalid origin.'), 403
  control = coordinator()
  try:
    if request.method == 'GET':
      result = control.status()
    else:
      data = request.get_json(silent=True)
      if not isinstance(data, dict):
        raise ValueError('Expected a model reboot request.')
      if set(data) == {'cancel'} and data['cancel'] is True:
        result = control.cancel()
      elif set(data) == {'cancelDevice'} and data['cancelDevice'] is True:
        result = control.cancel(device_only=True)
      elif set(data) == {'model'}:
        result = control.submit(data['model'])
      else:
        raise ValueError('Choose a model or cancel the pending request.')
    response = jsonify(result)
    response.headers['Cache-Control'] = 'no-store'
    return response
  except ValueError as error:
    return jsonify(error=str(error)), 400


@app.route('/toadpilot/trips')
@app.route('/ragepilot/trips')
def ragepilot_trips_route():
  from openpilot.selfdrive.frogpilot.diagnostics import list_trips
  response = jsonify(trips=list_trips())
  response.headers['Cache-Control'] = 'no-store'
  return response


@app.route('/toadpilot/trips/<trace_id>/download')
@app.route('/ragepilot/trips/<trace_id>/download')
def ragepilot_trip_download(trace_id):
  import re
  from openpilot.selfdrive.frogpilot.diagnostics import ROOT
  if not re.fullmatch(r'\d{8}T\d{6}Z-[a-f0-9]{8}-\d{3,6}', trace_id):
    return jsonify(error='Unknown trip.'), 404
  return send_from_directory(ROOT, trace_id + '.jsonl', as_attachment=True, mimetype='application/x-ndjson')


@app.route('/toadpilot/trips/<trace_id>')
@app.route('/ragepilot/trips/<trace_id>')
def ragepilot_trip_route(trace_id):
  from openpilot.selfdrive.frogpilot.diagnostics import read_trip
  try:
    return jsonify(read_trip(trace_id))
  except (ValueError, OSError):
    return jsonify(error='Unknown trip.'), 404


@app.route("/start_accel_ramp", methods=['GET', 'POST'])
def start_accel_ramp_route():
  try:
    if request.method == 'GET':
      response = jsonify(fleet.get_start_accel_ramp_state())
      response.headers["Cache-Control"] = "no-store"
      return response

    request_data = request.get_json(silent=True)
    if not isinstance(request_data, dict):
      return jsonify({"error": "Start acceleration ramp setting must be a JSON object."}), 400

    response = jsonify(fleet.set_start_accel_ramp(request_data))
    response.headers["Cache-Control"] = "no-store"
    return response, 200
  except ValueError as error:
    return jsonify({"error": str(error)}), 400
  except Exception as error:
    return jsonify({"error": "Failed to access the start acceleration ramp setting.", "details": str(error)}), 500


@app.route("/toadpilot/reset_tune", methods=['POST'])
@app.route("/ragepilot/reset_tune", methods=['POST'])
def reset_ragepilot_tune_route():
  try:
    request_data = request.get_json(silent=True)
    if not isinstance(request_data, dict) or set(request_data) != {"confirm"} or request_data["confirm"] is not True:
      return jsonify({"error": "Reset requires a JSON confirmation object."}), 400

    return jsonify(fleet.reset_ragepilot_tune()), 200
  except ValueError as error:
    return jsonify({"error": str(error)}), 400
  except Exception as error:
    return jsonify({"error": "Failed to reset RAGEPILOT learning data.", "details": str(error)}), 500

@app.route("/reset_toggle_values", methods=['POST'])
def reset_toggle_values_route():
  try:
    fleet.reset_toggle_values()
    return jsonify({"message": "Toggles reset successfully! Rebooting..."}), 200
  except Exception as error:
    return jsonify({"error": "Failed to reset toggles...", "details": str(error)}), 400

@app.route("/store_toggle_values", methods=['POST'])
def store_toggle_values_route():
  try:
    updated_values = request.get_json()
    fleet.store_toggle_values(updated_values)
    return jsonify({"message": "Values updated successfully"}), 200
  except Exception as error:
    return jsonify({"error": "Failed to update values", "details": str(error)}), 400

@app.route("/capture_tmux_log", methods=['POST'])
def capture_tmux_log_route():
  try:
    log_filename = fleet.capture_tmux_log()
    return jsonify({"message": "Captured console log successfully!", "log_file": log_filename}), 200
  except Exception as error:
    return jsonify({"error": "Failed to capture the console log...", "details": str(error)}), 400

@app.route("/download_tmux_log/<filename>", methods=['GET'])
def download_tmux_log(filename):
  try:
    return send_from_directory(fleet.TMUX_LOGS_PATH, filename, as_attachment=True)
  except Exception as error:
    return jsonify({"error": "Failed to download the file...", "details": str(error)}), 400

@app.route("/lock_doors", methods=['POST'])
def lock_doors_route():
  try:
    fleet.lock_doors()
    return jsonify({"message": "Doors locked successfully!"}), 200
  except Exception as error:
    return jsonify({"error": "Failed to lock doors...", "details": str(error)}), 400

@app.route("/unlock_doors", methods=['POST'])
def unlock_doors_route():
  try:
    fleet.unlock_doors()
    return jsonify({"message": "Doors unlocked successfully!"}), 200
  except Exception as error:
    return jsonify({"error": "Failed to unlock doors...", "details": str(error)}), 400

@app.route("/reboot_device", methods=['POST'])
def reboot_device_route():
  from openpilot.selfdrive.frogpilot.model_reboot import coordinator
  try:
    return jsonify(coordinator().submit_device()), 202
  except ValueError as error:
    return jsonify(error=str(error)), 409

def main():
  try:
    set_core_affinity([0, 1, 2, 3])
  except Exception:
    cloudlog.exception("fleet_manager: failed to set core affinity")
  app.secret_key = secrets.token_hex(32)
  app.run(host="0.0.0.0", port=8082)


if __name__ == '__main__':
  main()
