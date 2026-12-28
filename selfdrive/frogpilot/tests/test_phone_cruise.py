import secrets
import time
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace as NS
from unittest.mock import patch

import pytest
from cereal import car
from openpilot.selfdrive.controls.lib.drive_helpers import VCruiseHelper
from openpilot.selfdrive.frogpilot import phone_cruise as phone
from openpilot.selfdrive.frogpilot.fleetmanager import hal_tls


@pytest.fixture
def setup():
  cp = car.CarParams.new_message(carName='toyota', pcmCruise=True, openpilotLongitudinalControl=True)
  helper = VCruiseHelper(cp)
  cs = car.CarState.new_message(canValid=True, vEgo=20.)
  cs.cruiseState.available = cs.cruiseState.enabled = True
  toggles = NS(speed_limit_controller=True, custom_cruise_increase=1, custom_cruise_increase_long=5, set_speed_offset=0)
  helper.update_v_cruise(cs, True, False, False, toggles, (80., 85.))
  address = b'\0test-' + secrets.token_bytes(10)
  receiver = phone.PhoneCruise(address)

  def tick(now, active=True, sign=(80., 85.)):
    receiver.update(helper, cs, active, toggles, sign, now)

  def call(now, ticket=0, target=0., **kwargs):
    with ThreadPoolExecutor(1) as executor:
      future = executor.submit(phone.exchange, int(ticket), target, address)
      for _ in range(100):
        tick(now, **kwargs)
        if future.done():
          return future.result()
        time.sleep(.001)
      return future.result()

  tick(0.)
  try:
    yield helper, cs, toggles, tick, call
  finally:
    receiver.channel.close()


def test_max_once_then_wheel_then_sign(setup):
  helper, cs, toggles, tick, call = setup
  ticket = call(2.)['ticket']
  assert ticket != '0'
  assert call(3., ticket, 80.5)['current'] == 80.5
  assert helper.v_cruise_cluster_kph == 80.5
  assert call(4.5, ticket, 85.)['ticket'] == '0'
  for pressed in (True, False):
    cs.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise', pressed=pressed)]
    helper.update_v_cruise(cs, True, False, False, toggles, (80., 85.))
    tick(5.)
  assert helper.v_cruise_kph == 82.1
  cs.buttonEvents = []
  helper.update_v_cruise(cs, True, False, False, toggles, (60., 65.))
  assert helper.v_cruise_kph == 65.


@pytest.mark.parametrize('interruption', ['button', 'gas', 'brake', 'disable', 'stale', 'sign', 'expired', 'above', 'below', 'nan', 'unsupported'])
def test_fail_closed(setup, interruption):
  helper, cs, toggles, tick, call = setup
  ticket = call(2.)['ticket']
  assert ticket != '0'
  cs.gasPressed = interruption == 'gas'
  cs.brakePressed = interruption == 'brake'
  cs.canValid = interruption != 'stale'
  if interruption == 'button':
    cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=True)]
  toggles.speed_limit_controller = interruption != 'unsupported'
  tick(3., active=interruption != 'disable', sign=None if interruption == 'sign' else (80., 85.))
  cs.gasPressed = cs.brakePressed = False
  cs.canValid = True
  cs.buttonEvents = []
  target = {'above':86., 'below':60., 'nan':float('nan')}.get(interruption, 80.5)
  assert call(11. if interruption == 'expired' else 5., ticket, target)['ticket'] == '0'
  assert helper.v_cruise_kph == 85.


def test_pairing(tmp_path):
  address = '192.168.1.6'
  base = 'https://' + address + ':8443'
  with patch.object(hal_tls, 'STORE', tmp_path):
    app = hal_tls.voice_app(address)
  client = app.test_client()

  def post(data, who=client, origin=base):
    return who.post('/ragepilot/cruise', base_url=base, headers={'Origin':origin}, json=data)

  body = dict(ticket='123', speed=50, unit='mph')
  with patch('openpilot.selfdrive.frogpilot.fleetmanager.cruise.question') as question, \
       patch('openpilot.selfdrive.frogpilot.fleetmanager.cruise.exchange') as exchange:
    assert post(body, origin='http://other').status_code == 403
    assert not post(body).json['paired']
    question.return_value = dict(active=True)
    pending = post(dict(action='pair')).json
    assert post(dict(token='wrong')).status_code == 403
    assert post(dict(token=pending['token'])).json['waiting']
    exchange.assert_not_called()
    question.return_value = dict(active=True, answer=True)
    assert post(dict(token=pending['token'])).json['paired']
    assert not post(body, app.test_client()).json['paired']
    assert post(dict(body, speed=True)).status_code == 400
    exchange.return_value = dict(ticket='123', current=80.5)
    assert post(body).json['applied']
    exchange.assert_called_once_with(123, 80.5)
    assert not post(dict(action='forget')).json['paired']
    assert not post(body).json['paired']


def test_manual_max_without_sign_control(setup):
  helper, cs, toggles, tick, call = setup
  toggles.speed_limit_controller = False
  cs.cruiseState.speed = 25.
  def update(enabled=True):
    helper.update_v_cruise(cs, enabled, False, False, toggles, (60., 65.))
  update()
  tick(1.)
  choices = call(3.)
  assert choices['high'] == 90.
  assert call(3.1, choices['ticket'], 91.)['ticket'] == '0'
  assert call(3.2, choices['ticket'], 84.)['current'] == 84.
  for _ in range(100):
    update()
    assert helper.v_cruise_kph == helper.v_cruise_cluster_kph == 84.
  tick(4.)
  choices = call(6.)
  assert call(6.1, choices['ticket'], 87.)['current'] == 87.
  for pressed in (True, False):
    cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise', pressed=pressed)]
    update()
  assert helper.v_cruise_kph == 85.4
  cs.buttonEvents = []
  cs.cruiseState.speed = 23.
  update()
  assert helper.v_cruise_kph <= 23.*3.6
  cs.cruiseState.speed = 25.
  update(False)
  update()
  assert helper.manual_max_kph is None and helper.v_cruise_kph == 90.
