"""The existing HTTPS settings endpoint owns only a passive Pi review toggle."""
from unittest.mock import Mock

from cereal import messaging
from flask import Flask
from openpilot.system.manager import headless, screenless_controls

from openpilot.tools.orange_pi.shadow.state import SETTING, Store
from openpilot.tools.orange_pi.shadow.test_worker import BASE, DT, Feed, packet
from openpilot.tools.orange_pi.shadow.worker import SERVICES, Observer


def test_shadow_settings(tmp_path, monkeypatch):
  store = Store(tmp_path / 'settings', tmp_path / 'runtime', lambda: BASE)
  fleet = Mock()
  fleet.cockpit_controls.side_effect = lambda *, device: dict(values={'telemetry': False})
  offroad = False
  phone = screenless_controls.PhoneSettings(fleet, lambda: offroad, lambda: False, tmp_path, shadow=store)
  monkeypatch.setattr(phone, 'recognized', lambda _: False)
  monkeypatch.setattr(phone, 'paired', lambda token: token == 'approved')
  app = Flask(__name__)
  headless.configure(app, lambda: offroad, lambda: dict(observer=False), phone)
  client = app.test_client()
  base = 'https://example.local:8443'
  route = screenless_controls.CONTROLS
  options = dict(base_url=base, environ_overrides={'ragepilot.wifi': True})

  def change(fields, origin=base):
    return client.post(route, json=fields, headers={'Origin': origin}, **options)

  enable = {SETTING: 'shadow'}
  assert change(enable).status_code == 403
  assert not store.config.exists()
  client.set_cookie(screenless_controls.COOKIE, 'approved', domain='example.local')
  assert change(enable, 'https://unrelated.local').status_code == 403
  assert client.get(route, **options).json['values'][SETTING] == 'off'
  for bad in (None, 1, True, 'live', 'enabled', ['shadow'], {}, 'SHADOW'):
    assert change({SETTING: bad}).status_code == 400
  assert change({**enable, 'telemetry': True}).status_code == 400
  assert not store.config.exists()
  for offroad in (False, True):
    on = change(enable).json
    assert on['writable'] == offroad
    assert on['values'][SETTING] == store.setting()[0] == 'shadow'
    assert on['shadow'] == dict(mode='shadow', active=False, controls=False, reason='waiting_worker')
    assert not on['queued']
    store.publish(store.setting()[1], dict(reason='estimate', controls=False, estimate_mps2=.5, frame_ns=BASE))
    read = client.get(route, **options).json
    assert read['shadow']['estimate_mps2'] == .5 and not read['shadow']['controls']
    assert 'generation' not in read['shadow']
    assert change({SETTING: 'live'}).status_code == 400
    assert store.setting()[0] == 'shadow'
    assert change({SETTING: 'off'}).json['shadow']['reason'] == 'off'
    assert store.setting()[0] == 'off'
  # Any attempted write through fleet.cockpit_controls would fail the keyword-only stub.
  assert all(not call.args for call in fleet.cockpit_controls.call_args_list)


def test_shadow_cereal_fields():
  # Real message types and the real Pi wire schema, without publisher sockets.
  observer = Observer()
  for index in range(4):
    feed = Feed().select(index)
    for service in SERVICES:
      event = messaging.new_message(service)
      fields = getattr(event, service)
      if service == 'radarState':
        fields.mdMonoTime = feed.logMonoTime['modelV2']
        if index != 3:
          fields.leadOne = {'status': False}
      else:
        for name, value in vars(feed[service]).items():
          if name == 'position':
            value = vars(value)
          setattr(fields, name, value)
      feed[service] = getattr(event.as_reader(), service)
    result = observer.step(feed, BASE + (index+1) * DT, 'usb', packet(index))
    assert not result['controls']
    assert result['reason'] == ('confirming', 'confirming', 'estimate', 'unknown_lead')[index]
