from unittest.mock import patch

import pytest

from openpilot.selfdrive.frogpilot.diagnostics import cockpit_snapshot
from openpilot.selfdrive.frogpilot.fleetmanager import helpers
from openpilot.selfdrive.frogpilot.fleetmanager.fleet_manager import app
from openpilot.selfdrive.frogpilot.tests.test_ragepilot_fleet import MemoryParams


def test_cockpit_controls():
  saved = MemoryParams({'IsOffroad': True, 'SpeedLimitController': True})
  with patch.object(helpers, 'params', saved), patch.object(helpers, 'params_memory', MemoryParams()), \
       patch.object(helpers, 'update_frogpilot_toggles') as update:
    client = app.test_client()
    url = '/ragepilot/controls'
    def save(body):
      return client.post(url, json=body, headers={'Origin':'http://localhost'})

    before = client.get(url).json
    assert before['writable'] and before['values']['speed_limit_controller']
    assert client.post(url, json={'telemetry':False}).status_code == 403
    for bad in ({'speed_limit_controller': 1}, {'experimental_max_torque': 1500}, {'traffic_mode_entry_time': 45},
                {'traffic_mode_max_speed_mph': 61}, {'automatic_traffic_mode': 'on'}, {'responsive_takeoff': False, 'telemetry': False}):
      assert save(bad).status_code == 400
    update.assert_not_called()
    assert not save({'speed_limit_controller': False}).json['values']['speed_limit_controller']
    assert not saved.get_bool('SpeedLimitController')
    for key, value in [('automatic_traffic_mode', True), ('traffic_mode_entry_time', 2.5), ('traffic_mode_max_speed_mph', 28)]:
      assert save({key: value}).json['values'][key] == value
    assert update.call_count == 4
    assert client.get(url).json['values']['traffic_mode_entry_time'] == 2.5
    saved.values['IsOffroad'] = False
    for onroad in (True, False):
      saved.values['IsOnroad'] = onroad
      assert not client.get(url).json['writable']
      assert save({'speed_limit_controller': True}).status_code == 400
      assert save({'automatic_traffic_mode': False}).status_code == 400
    assert update.call_count == 4


def test_cockpit_readings():
  sample = dict(speed=18, lane={'left_of_center_m': .07, 'lane_change': 'off'}, cruise_limit_mps=70.83333,
                radar_leads=[{'slot':1, 'gap':20}], path_evidence={'geometry':'weak_lines'})
  data = cockpit_snapshot(sample)
  assert data['cruise'] is None and data['offset'] is None and data['gap'] is None and data['speed'] == 18
  sample['path_evidence']['geometry'] = 'valid'
  assert cockpit_snapshot(sample)['offset'] == .07
  sample['lane']['lane_change'] = 'laneChangeStarting'
  assert cockpit_snapshot(sample)['offset'] is None


def test_ragepilot_routes():
  client = app.test_client()
  assert b'cockpit.js' in client.get('/').data
  assert client.get('/ragepilot/health').status_code == client.get('/toadpilot/health').status_code == 200
  assert client.get('/ragepilot/trips').status_code == 200


def test_posted_speed_offsets():
  saved = MemoryParams({'IsOffroad': True, 'Offset3': '10.000000', 'Offset4': '5.000000'})
  with patch.object(helpers, 'params', saved), patch.object(helpers, 'params_memory', MemoryParams()), \
       patch.object(helpers, 'update_frogpilot_toggles') as update:
    client = app.test_client()
    url = '/ragepilot/controls'
    def save(key, value):
      return client.post(url, json={key:value}, headers={'Origin':'http://localhost'})

    key = 'offset_mph_3'
    before = client.get(url).json
    assert before['values'][key] == 10 and len(before['offsets']) == 7
    assert before['offsets'][key]['lower'] == 35 and before['offsets'][key]['upper'] == 44
    for bad in (True, 100, -100, 3.5, '4'):
      assert save(key, bad).status_code == 400
    assert save(key, -1).json['values'][key] == -1
    assert saved.put_calls == [('Offset3', '-1')]
    saved.values['IsMetric'] = True
    assert save(key, 5).status_code == 400
    assert save('offset_km/h_7', 6).json['values']['offset_km/h_7'] == 6
    saved.values.update(IsOffroad=False, IsOnroad=True)
    assert save('offset_km/h_1', 2).status_code == 400
    assert update.call_count == 2


def test_apex_requires_live_lane_reference():
  status = dict(mode='apex', reference='midpoint', confirmed=True, age_s=.15, lane_reference=dict(active=True))
  def active(lat=True, **changes):
    return cockpit_snapshot(dict(lat_active=lat, recovery={**status, **changes}))['apex_active']
  assert active()
  assert not active(False)
  assert not active(mode='pulse')
  assert not active(reference='model')
  assert not active(confirmed=False)
  assert not active(lane_reference={'active': False})
  assert not active(lane_reference=None)
  for age in (None, -.01, .5, float('nan')):
    assert not active(age_s=age)


def test_steering_label_names_what_is_steering():
  lane = dict(active=True, holding=False, side='left', weight=1., reason='lane')
  status = dict(mode='apex', reference='single', confirmed=True, age_s=.15, lane_reference=lane)
  def read(lat=True, **changes):
    d = cockpit_snapshot(dict(lat_active=lat, recovery={**status, **changes}))
    return d['steering_source'], d['apex_active'], d['apex_side']
  assert read() == ('apex', True, 'left')
  assert read(lane_reference={**lane, 'side': 'right'}) == ('apex', True, 'right')
  # The last side stays in the status after both markings return.
  assert read(reference='midpoint') == ('apex', True, None)
  off = {**lane, 'active': False, 'reason': 'no_room'}
  assert read(reference='model', lane_reference=off) == ('model', False, None)
  assert read(reference='midpoint', lane_reference={**off, 'holding': True}) == (None, False, None)
  assert read(False) == (None, False, None)
  assert read(age_s=.5) == (None, False, None)
  assert read(mode='pulse') == (None, False, None)
  assert read(lane_reference=None) == (None, False, None)


@pytest.mark.parametrize('mode, count', [('apex', 5), ('pulse', 1)])
def test_model_steering_stays_fresh_in_apex(mode, count):
  # Run the actual schedule for one second without tracking or transitions.
  import ast
  import inspect
  import textwrap
  from types import SimpleNamespace as NS
  from openpilot.selfdrive.controls import controlsd
  source = textwrap.dedent(inspect.getsource(controlsd.Controls._publish_ragepilot_steering_status))
  tree = ast.parse(source)
  body = tree.body[0].body
  start = next(i for i, n in enumerate(body) if ast.unparse(n).startswith('now_monotonic'))
  end = next(i for i, n in enumerate(body) if ast.unparse(n).startswith('self.ragepilot_steering_last_publish_monotonic ='))
  tree.body[0].body = body[start:end+1] + ast.parse('sent.append(now_monotonic)').body
  clock, sent = [10.], []
  names = dict(vars(controlsd), time=NS(monotonic=lambda: clock[0]), sent=sent, transition=False, state='stock', transition_publish=False)
  exec(compile(tree, 'schedule', 'exec'), names)
  status = dict(centering_mode=mode, centering_condition='weak_lines', path_recovery_state='gated', lane_reference_active=False)
  c = NS(sm=NS(frame=1), starpilot_path_recovery=NS(status=status), last_lane_status=('weak_lines', 'gated', False), last_wide_lane_cue=None,
         ragepilot_steering_publish_pending=False, ragepilot_steering_last_publish_monotonic=9.99)
  for i in range(1, 101):
    c.sm.frame, clock[0] = i, 10.+i*.01
    names['_publish_ragepilot_steering_status'](c, None)
  assert count <= len(sent) <= count+1


def test_phone_uses_current_steering_and_expires_cached_health():
  import json
  from openpilot.selfdrive.frogpilot.diagnostics import HEALTH_KEY
  health = dict(published_at_unix=100., onroad=True, cockpit=dict(lateral=True, apex_active=False))
  steering = dict(published_at_unix=100.1, path_recovery_state='tracking', centering_mode='apex',
                  centering_reference='midpoint', path_recovery_confirmed=True, lane_reference_active=True,
                  lane_reference_weight=.05, path_recovery_curvature_delta=.0001)
  mem = MemoryParams({HEALTH_KEY: json.dumps(health)})
  with patch.object(helpers, 'params_memory', mem), patch('time.time', return_value=100.2) as clock:
    client = app.test_client()
    def read():
      mem.values['ToadPilotSteeringStatus'] = json.dumps(steering)
      return client.get('/ragepilot/health').json['cockpit']
    assert read()['apex_weight'] == .05
    steering.update(lane_reference_active=False)
    assert not read()['apex_active']
    steering.update(lane_reference_active=True, lane_reference_weight=1.)
    assert read()['apex_active']
    clock.return_value = 100.51
    assert read() is None
    health['published_at_unix'] = 100.6
    mem.values[HEALTH_KEY] = json.dumps(health)
    clock.return_value = 100.7
    assert not read()['apex_active']
