from unittest.mock import patch

from flask import Flask
import pytest

from openpilot.selfdrive.frogpilot.window_control import voice


@pytest.mark.parametrize('phrase,target,action,opening', [
  ('Hey Hal, lower.', 'all', 'down', None), ('raise', 'all', 'up', None),
  ('open all windows', 'all', 'down', None), ('raise front windows', 'front', 'up', None),
  ('lower rear windows half way', 'rear', 'position', 50),
  ('raise passenger rear window 25%', 'rear_right', 'position', 75),
  ('lower rear passenger window to twenty-five percent', 'rear_right', 'position', 25),
  ('lower the passenger window halfway', 'front_right', 'position', 50),
  ("roll up the driver's window", 'front_left', 'up', None),
  ('lower driver rear all the way', 'rear_left', 'down', None),
  ('rear left window down 30 percent', 'rear_left', 'position', 30),
  ('raise passenger', 'front_right', 'up', None),
])
def test_voice(phrase, target, action, opening):
  command, label = voice.parse(phrase)
  assert (command['window'], command['action'], command.get('open_percent')) == (target, action, opening)
  if opening:
    assert 'first' in label and str(opening) in label


@pytest.mark.parametrize('phrase', ['lower window', 'raise 120%', 'lower rear windows -1%', 'raise left and right',
                                    'raise windows by 50%', 'raise rear .5%', 'lower windows 25', 'open', 'close roof'])
def test_invalid(phrase):
  with pytest.raises(ValueError):
    voice.parse(phrase)


def test_window_ticket(tmp_path, monkeypatch):
  app = Flask(__name__)
  paired = False
  voice.register(app, lambda: paired)
  client = app.test_client()
  base = 'https://phone.local:8443'

  def post(data, origin=base):
    return client.post('/hal/windows', base_url=base, headers={'Origin':origin}, json=data)

  token = tmp_path / 'token'
  token.write_text('test')
  monkeypatch.setattr(voice, 'TOKEN_PATH', token)
  phrase = {'phrase':'lower passenger half'}
  with patch.object(voice.requests.Session, 'request') as send:
    assert post(phrase).status_code == 403
    paired = True
    assert post(phrase, 'https://other').status_code == 403
    assert post({'clear':'bogus'}).status_code == 400
    send.assert_not_called()
    vehicle = dict(fresh=True, gear='drive', speed=0, controls_active=False)
    send.return_value.json.return_value = dict(vehicle=vehicle, calibration={'front_right':{}}, active_job=None)
    assert post(phrase).status_code == 400
    vehicle.update(gear='park')
    ticket = post(phrase).json['ticket']
    assert post({'clear':ticket+'x'}).status_code == 400
    assert send.call_count == 2
    send.return_value.json.return_value = {'id':'job'}
    assert post({'clear':ticket}).json == {'job':'job'}
    job = send.call_args.kwargs['json']
    assert job['commands'] == [{'action':'position', 'window':'front_right', 'open_percent':50}]
    assert job['confirm_clear'] is True
    post({'clear':ticket})
    assert send.call_args.kwargs['json'] == job
