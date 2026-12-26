"""Short-lived offroad mirror for phone navigation prompts only."""
from threading import Lock
import time

from flask import jsonify, request

PAGES = {'/tools': 'Tools', '/tools#driving-settings': 'Driving settings', '/diagnostics': 'Trip diagnostics'}


def register(app, offroad):
  lock = Lock()
  pending = {}

  @app.route('/hal/question', methods=['GET', 'POST'])
  def hal_question():
    with lock:
      now = time.monotonic()
      if pending.get('until', 0) <= now or not offroad():
        pending.clear()
      local = request.remote_addr in ('127.0.0.1', '::1')
      if request.method == 'GET':
        if not local or not pending or pending.get('answer') is not None:
          return jsonify(active=False)
        return jsonify(active=True, id=pending['id'], page=pending['page'],
                       remaining=int(1000*(pending['until']-now)))
      data = request.get_json(silent=True)
      if not isinstance(data, dict) or not isinstance(data.get('id'), str) or len(data['id']) != 32:
        return jsonify(error='Invalid request'), 400
      if not offroad():
        return jsonify(active=False)
      # Only the local HTTPS service can initiate a MAX pairing request.
      # The approval itself is the native Overview's loopback-only answer.
      if local and set(data) == {'pair', 'id'} and data['pair'] is True and not pending:
        pending.update(id=data['id'], page='cruise MAX · ' + data['id'][:4], until=now+8., answer=None)
      if set(data) == {'path', 'id'} and isinstance(data['path'], str) and data['path'] in PAGES and not pending:
        pending.update(id=data['id'], page=PAGES[data['path']], until=now+8., answer=None)
      if not pending or pending['id'] != data['id']:
        return jsonify(active=False)
      if data.get('clear') is True:
        pending.clear()
        return jsonify(active=False)
      if local and type(data.get('answer')) is bool and pending.get('answer') is None:
        pending['answer'] = data['answer']
      return jsonify(active=True, answer=pending.get('answer'))


def cruise_units():
  from openpilot.common.params import Params
  return {b'0': 'mph', b'1': 'km/h'}.get(Params().get('IsMetric'), '')
