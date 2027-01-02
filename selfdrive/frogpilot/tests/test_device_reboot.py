from types import SimpleNamespace as NS
from unittest.mock import patch

from flask import Flask
import pytest

from openpilot.selfdrive.frogpilot.fleetmanager import device_reboot as power
from openpilot.selfdrive.frogpilot.tests.test_model_reboot import Params, State


def test_confirmation_is_paired_same_origin_single_use(monkeypatch):
  paired = False
  app = Flask(__name__)
  power.register(app, lambda: paired)
  client = app.test_client()
  address = 'https://device.local:8443'
  url = '/ragepilot/device-reboot'
  review = dict(action='review')
  def post(data, origin=address):
    return client.post(url, base_url=address, headers={'Origin':origin}, json=data)

  with patch.object(power, 'confirm', return_value=dict(state='rebooting')) as reboot:
    assert post(review).status_code == 403
    paired = True
    assert post(review, 'https://elsewhere').status_code == 403
    assert client.get(url).status_code == 405
    assert post(dict(confirm=True)).status_code == 400
    assert post(dict(confirm='unknown')).status_code == 409
    payload = dict(confirm=post(review).json['ticket'])
    with monkeypatch.context() as m:
      m.setattr(power.time, 'monotonic', lambda: 1e15)
      assert post(payload).status_code == 409
    payload = dict(confirm=post(review).json['ticket'])
    paired = False
    assert post(payload).status_code == 403
    paired = True
    reboot.assert_not_called()
    assert post(payload).status_code == 202
    assert post(payload).status_code == 409
    reboot.assert_called_once_with()


def state():
  sm = State()
  bus = NS(totalRxCnt=0, totalTxCnt=0)
  sm.update(managerState=NS(), pandaStates=[NS(ignitionLine=True, ignitionCan=False, canState0=bus, canState1=bus, canState2=bus)])
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.recv_time = dict.fromkeys(sm, 10.)
  sm.logMonoTime = dict.fromkeys(sm, int(10e9))
  sm['frogpilotCarState'].vehicleState.init('wheelSpeeds')
  return sm


@pytest.mark.parametrize('blocker', ['cruise', 'enabled', 'controls', 'longitudinal', 'ignition', 'stale', 'can'])
def test_reboot_requires_cruise_off_and_disengagement(blocker):
  sm, params = state(), Params()
  car = sm['frogpilotCarState'].vehicleState
  assert power.ready(sm, 10., params, params)[0]
  if blocker == 'enabled': car.cruiseState.enabled = True
  if blocker == 'longitudinal': sm['carControl'].longActive = True
  if blocker == 'cruise': car.cruiseState.available = True
  if blocker == 'controls': sm['carControl'].latActive = True
  if blocker == 'ignition': sm['pandaStates'][0].ignitionLine = False
  if blocker == 'stale': sm.valid['managerState'] = False
  if blocker == 'can': car.canValid = False
  assert not power.ready(sm, 10., params, params)[0]


def test_detached_device_needs_offroad_and_silent_can():
  sm, params, shared = state(), Params(), Params()
  params.data.update(IsOffroad=b'1', IsOnroad=b'0')
  shared.data['IsOnroad'] = False
  sm['deviceState'].started = sm['pandaStates'][0].ignitionLine = False
  for name in (*power.model_reboot.SERVICES, 'carState'):
    sm.alive[name] = False
  assert power.ready(sm, 10., params, shared)[0]
  assert not power.ready(sm, 15., params, shared)[0]
  sm['pandaStates'][0].canState0.totalRxCnt = 1
  assert not power.ready(sm, 10., params, shared)[0]


def test_web_reboot_checks_cruise_and_controls_independently_of_gear():
  sm, params = state(), Params()
  car = sm['frogpilotCarState'].vehicleState
  car.gearShifter = 'drive'
  car.standstill = False
  car.vEgo = car.wheelSpeeds.rl = 12.
  assert power.ready(sm, 10., params, params)[0]
  sm['carControl'].latActive = True
  assert not power.ready(sm, 10., params, params)[0]


@pytest.mark.parametrize('device', [True, False])
def test_drive_reboot_requires_main_off_and_fresh_inactive_commands(device):
  sm, params = state(), Params()
  car = sm['frogpilotCarState'].vehicleState
  car.gearShifter, car.standstill, car.vEgo = 'drive', False, 14.
  car.wheelSpeeds.fl = car.wheelSpeeds.fr = car.wheelSpeeds.rl = car.wheelSpeeds.rr = 14.

  def check():
    if device:
      return power.ready(sm, 10., params, params)
    return power.model_reboot.disengagement_snapshot(sm, 10., params)

  car.cruiseState.enabled, car.cruiseState.available = False, True
  ok, message = check()
  assert not ok and 'MAIN' in message and 'Cancel' in message
  car.cruiseState.available = False
  assert check()[0]
  for field in ('latActive', 'longActive'):
    setattr(sm['carControl'], field, True)
    assert not check()[0]
    setattr(sm['carControl'], field, False)
  sm.logMonoTime['carControl'] = int(9e9)
  assert not check()[0]
  assert not params.get_bool('DoReboot')


def test_device_confirmation_queues_once_and_can_cancel_while_main_on():
  app = Flask(__name__)
  power.register(app, lambda: True)
  client = app.test_client()
  control = power.model_reboot.ModelReboot(Params(), lambda _: False)
  origin = 'https://device.local:8443'

  def post(**data):
    return client.post('/ragepilot/device-reboot', base_url=origin, headers={'Origin': origin}, json=data)

  with patch.object(power.model_reboot, 'coordinator', return_value=control), patch('threading.Thread.start') as start:
    result = post(confirm=post(action='review').json['ticket'])
    assert result.status_code == 202 and result.json['pending']
    start.assert_called_once()
    assert post(action='status').json['pending']
    assert post(action='cancel').json['state'] == 'cancelled'
    assert not control.params.get_bool('DoReboot')
