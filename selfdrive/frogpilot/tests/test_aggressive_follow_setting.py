"""The phone edits the same Aggressive follow time as the touchscreen."""
from flask import Flask

from openpilot.selfdrive.frogpilot.fleetmanager import helpers
from openpilot.selfdrive.frogpilot.tests.test_ragepilot_fleet import MemoryParams
from openpilot.system.manager.screenless_controls import CONTROLS, PhoneSettings


def test_aggressive_follow_settings(tmp_path, monkeypatch):
  saved = MemoryParams({'IsOffroad': True, 'CarModel': 'TOYOTA_CAMRY_TSS2', 'CustomPersonalities': True,
                        'AggressivePersonalityProfile': True, 'AggressiveFollow': '1.070000', 'StandardFollow': '1.45',
                        'TuningLevelConfirmed': True, 'TuningLevel': '3'})
  monkeypatch.setattr(helpers, 'params', saved)
  monkeypatch.setattr(helpers, 'params_memory', MemoryParams())
  monkeypatch.setattr(helpers, 'update_frogpilot_toggles', lambda: None)
  offroad = True
  phone = PhoneSettings(helpers, lambda: offroad, lambda: True, tmp_path)
  with Flask(__name__).app_context():
    assert phone.handle(CONTROLS).json['values']['aggressive_follow'] == 1.07
    for value in (True, None, '1.01', .99, 5.01, 1.001, float('nan')):
      assert phone.handle(CONTROLS, {'aggressive_follow': value})[1] == 400
    offroad = False
    # The same bounds apply while driving, and the value saves at once.
    saved.values.update(IsOffroad=False, IsOnroad=True)
    assert phone.handle(CONTROLS, {'aggressive_follow': 5.01})[1] == 400
    assert not saved.put_calls
    assert phone.handle(CONTROLS, {'aggressive_follow': 1.12}).json['values']['aggressive_follow'] == 1.12
    saved.values.update(IsOffroad=True, IsOnroad=False)
    offroad = True
    for value in (1.08, 1.09, 1.1, 5., 1.):
      assert phone.handle(CONTROLS, {'aggressive_follow': value}).json['values']['aggressive_follow'] == value
      assert float(saved.get('AggressiveFollow')) == value
    assert saved.get('StandardFollow') == b'1.45'
    for key, value in [('TuningLevel', '1'), ('CustomPersonalities', False), ('AggressivePersonalityProfile', False)]:
      with monkeypatch.context() as patch:
        patch.setitem(saved.values, key, value)
        assert 'aggressive_follow' not in phone.handle(CONTROLS).json['values']
        assert phone.handle(CONTROLS, {'aggressive_follow': 1.25})[1] == 400


def test_onroad_steering_preference(tmp_path, monkeypatch):
  saved = MemoryParams({'CarModel': 'TOYOTA_CAMRY_TSS2', 'RagePilotSteeringMode': 'apex'})
  monkeypatch.setattr(helpers, 'params', saved)
  monkeypatch.setattr(helpers, 'params_memory', MemoryParams())
  phone = PhoneSettings(helpers, lambda: False, lambda: False, tmp_path)
  with Flask(__name__).app_context():
    for mode in ('solo', 'apex'):
      result = phone.handle(CONTROLS, {'steering_mode': mode})
      assert result.json['values']['steering_mode'] == mode
      assert not result.json['writable']
    assert phone.handle(CONTROLS, {'steering_mode': 'invalid'})[1] == 400
    assert phone.handle(CONTROLS, {'confidence': 60}).json['values']['confidence'] == 60
    assert phone.handle(CONTROLS, {'confidence': 59})[1] == 400
    assert phone.handle(CONTROLS, {'steering_mode': 'solo', 'confidence': 60})[1] == 400
    assert saved.get('RagePilotSteeringMode') == b'apex'


def test_settings_while_driving(tmp_path, monkeypatch):
  saved = MemoryParams({'CarModel': 'TOYOTA_CAMRY_TSS2', 'IsOnroad': True, 'IsOffroad': False, 'SpeedLimitController': True})
  monkeypatch.setattr(helpers, 'params', saved)
  monkeypatch.setattr(helpers, 'params_memory', MemoryParams())
  monkeypatch.setattr(helpers, 'update_frogpilot_toggles', lambda: None)
  engaged, steering = True, True
  phone = PhoneSettings(helpers, lambda: False, lambda: False, tmp_path,
                        idle=lambda: (not engaged, not engaged and not steering))
  with Flask(__name__).app_context():
    before = phone.handle(CONTROLS).json
    assert before['live'] and not before['writable']
    for key, value in [('personality', '2'), ('traffic_mode_entry_time', 2.5), ('telemetry', False), ('pickup', 'gentle'),
                       ('takeoff_style', 'planner'), ('offset_mph_3', 4)]:
      result = phone.handle(CONTROLS, {key: value}).json
      assert result['values'][key] == value and not result['queued'], key
    # MAX must not jump to the car's own set speed under an engaged controller.
    for key in ('speed_limit_controller', 'matched_lead_prediction', 'live_steering_delay'):
      old = before['values'][key]
      result = phone.handle(CONTROLS, {key: not old}).json
      assert result['values'][key] is old and result['queued'][key] is (not old)
    phone.tick()
    assert len(phone.pending) == 3
    engaged = False
    phone.tick()
    assert list(phone.pending) == ['live_steering_delay']
    steering = False
    phone.tick()
    after = phone.handle(CONTROLS).json
    assert not after['queued'] and not after['values']['speed_limit_controller']
    assert after['values']['live_steering_delay'] is not before['values']['live_steering_delay']
  # Other callers keep their own checks.
  for call in (lambda: helpers.cockpit_controls({'personality': '0'}, device=True), lambda: helpers.cockpit_controls({'telemetry': True})):
    try:
      call()
    except ValueError:
      continue
    raise AssertionError('saved without the phone handler')
