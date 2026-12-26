import json
import time
from unittest.mock import patch


def test_phone_status_and_confirmation():
  from openpilot.selfdrive.frogpilot.fleetmanager.fleet_manager import app, fleet
  phone = app.test_client()
  local = app.test_client()
  phone.environ_base['REMOTE_ADDR'] = '192.0.2.4'
  key = 'a'*32
  with patch.object(fleet, 'params') as params, patch.object(fleet, 'params_memory') as memory, \
       patch.object(fleet, 'get_ragepilot_models') as models, patch.object(fleet, '_get_ragepilot_road_state') as road:
    models.return_value = dict(selected='ms', models=[dict(id='ms', name='MacroStiff', installed=True)])
    params.get.return_value = b'1'
    memory.get.return_value = json.dumps(dict(published_at_unix=time.time(), memory_percent=46, secret='private'))
    assert b'Hey Hal' in phone.get('/hal').data
    assert phone.get('/static/hal.js').status_code == 200
    result = phone.get('/hal/status').json
    assert result['fresh'] and result['selected'] == 'MacroStiff' and 'secret' not in result
    assert result['speed_limit'] is True
    memory.get.return_value = '{"published_at_unix":1,"memory_percent":99}'
    assert phone.get('/hal/status').json['memory'] is None
    assert phone.post('/hal/status').status_code == 405
    road.return_value = dict(offroad_confirmed=True)
    def send(**data):
      return phone.post('/hal/question',json=dict(id=key, **data)).json
    assert not send(pair=True)['active']
    assert local.post('/hal/question', json=dict(id=key, pair=True)).json['active']
    assert local.get('/hal/question').json['page'] == 'cruise MAX · aaaa'
    assert send(answer=True)['answer'] is None
    assert local.post('/hal/question', json=dict(id=key, answer=True)).json['answer'] is True
    send(clear=True)
    assert not send(path='/reboot_device')['active']
    assert send(path='/tools')['active']
    assert not phone.get('/hal/question').json['active']
    assert local.get('/hal/question').json['page'] == 'Tools'
    assert send(answer=True)['answer'] is None
    assert local.post('/hal/question',json=dict(id=key,answer=False)).json['answer'] is False
    assert send()['answer'] is False
    send(clear=True)
    assert send(path='/diagnostics')['active']
    road.return_value = dict(offroad_confirmed=False)
    assert not local.get('/hal/question').json['active']
    assert not send(path='/tools')['active']
    params.put.assert_not_called()
    params.put_bool.assert_not_called()
