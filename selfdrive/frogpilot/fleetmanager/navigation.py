"""Navigation actions for the paired HTTPS cockpit."""
import json
import re
import threading
import time

from flask import jsonify, request

from openpilot.selfdrive.frogpilot.diagnostics import HEALTH_KEY
from openpilot.selfdrive.frogpilot.fleetmanager import helpers as fleet
from openpilot.selfdrive.frogpilot.ragepilot import read_json_status
from openpilot.selfdrive.frogpilot.navigation.display_route import route_id


def place(entry):
  if not isinstance(entry, dict):
    raise ValueError('Choose a destination.')
  lat, lon = entry.get('latitude'), entry.get('longitude')
  name = entry.get('place_name')
  if (type(lat) not in (int, float) or type(lon) not in (int, float)
      or not isinstance(name, str) or not 1 <= len(name.strip()) <= 320):
    raise ValueError('Choose an address or pin.')
  return fleet.destination(lat, lon, name.strip())


def status(summary=False):
  p = fleet.params
  raw = p.get('NavDestination')
  data = dict(active=None, guidance=None)
  if raw:
    try:
      data['active'] = place(json.loads(raw))
    except (TypeError, ValueError):
      pass
    health = read_json_status(HEALTH_KEY, fleet.params_memory)
    if (health.get('onroad') and 0 <= time.time()-health.get('published_at_unix', 0) < .75 and
        health.get('_destination') == route_id(raw)):
      data['guidance'] = health.get('_guidance')
  if not summary:
    data.update(keys=fleet.mapbox_key_status(), saved=[])
    for entry in fleet.saved_destinations()[:15]:
      try:
        data['saved'].append(dict(place(entry), label=str(entry.get('label', ''))[:12]))
      except ValueError:
        continue
  return data


def register(app, paired, offroad):
  lock = threading.Lock()

  @app.route('/ragepilot/navigation', methods=['GET', 'POST'])
  def cockpit_navigation():
    if not request.is_secure or not paired():
      return jsonify(error='Open Navigation on the paired phone.'), 403
    if request.method in ('GET', 'HEAD'):
      return jsonify(status(request.args.get('summary') == '1'))
    if (request.headers.get('Origin') != request.host_url.rstrip('/') or not request.is_json or
        not request.content_length or request.content_length > 4096):
      return jsonify(error='Use the HTTPS cockpit.'), 403
    body = request.get_json(silent=True)
    try:
      if not isinstance(body, dict):
        raise ValueError('Choose a navigation action.')
      if set(body) == {'search'}:
        return jsonify(results=fleet.search_destinations(body['search']))
      if body == {'action':'test'}:
        return jsonify(checks=fleet.check_mapbox_key())
      with lock:
        if set(body) == {'public'}:
          if not offroad():
            return jsonify(error='Change the Mapbox key while offroad.'), 409
          token = body['public']
          if not isinstance(token, str) or not re.fullmatch(r'pk\.[a-zA-Z0-9._-]{8,2048}', token.strip()):
            raise ValueError('Enter a valid public Mapbox key starting with pk.')
          fleet.save_mapbox_keys(token, None)
        elif set(body) == {'destination'}:
          if not any(fleet.mapbox_key_status().values()):
            raise ValueError('Add a Mapbox key for directions.')
          fleet.set_destination(place(body['destination']))
        elif body == {'action':'stop'}:
          fleet.params.remove('NavDestination')
          fleet.params.remove('NavDestinationWaypoints')
        else:
          raise ValueError('Choose a destination or key action.')
        return jsonify(status())
    except ValueError as error:
      return jsonify(error=str(error)), 400
    except (OSError, TypeError, AttributeError, OverflowError):
      return jsonify(error='Navigation is unavailable.'), 503
