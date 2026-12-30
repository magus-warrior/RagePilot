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
    assert phone.handle(CONTROLS, {'aggressive_follow': 1.08})[1] == 409
    assert phone.pending is None
    assert not saved.put_calls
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
    assert phone.handle(CONTROLS, {'confidence': 60})[1] == 409
    assert phone.handle(CONTROLS, {'steering_mode': 'solo', 'confidence': 60})[1] == 400
    assert saved.get('RagePilotSteeringMode') == b'apex'
