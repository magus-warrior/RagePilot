from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import pytest

from cereal import custom

from openpilot.selfdrive.frogpilot.model_reboot import ModelReboot, disengagement_snapshot


class Params:
  def __init__(self):
    self.data = {'Model': b'old', 'ModelRandomizer': True, 'IsOffroad': False, 'IsOnroad': True}
  def get(self, key):
    return self.data.get(key)
  def get_bool(self, key):
    return bool(self.data.get(key, False))
  def put(self, key, value):
    self.data[key] = value
  def put_bool(self, key, value):
    self.data[key] = value


class State(dict):
  def __init__(self):
    packet = custom.FrogPilotCarState.new_message()
    car = packet.init('vehicleState')
    car.canValid = True
    car.init("cruiseState")
    car.gearShifter = 'park'
    car.standstill = True
    super().__init__(deviceState=NS(started=True), frogpilotCarState=packet,
      controlsState=NS(enabled=False), carControl=NS(enabled=False, latActive=False, longActive=False))
    self.valid = dict.fromkeys(self, True)
    self.alive = dict.fromkeys(self, True)
    self.recv_time = dict.fromkeys(self, 10.)
    self.logMonoTime = dict.fromkeys(self, int(10e9))


@pytest.mark.parametrize('blocker', ['cruise', 'controls', 'enabled', 'steering', 'acceleration', 'invalid', 'dead', 'stale', 'old_source', 'future', 'missing_device'])
def test_reboot_requires_every_disengagement_check(blocker):
  state, params = State(), Params()
  assert disengagement_snapshot(state, 10., params)[0]
  if blocker == 'cruise': state['frogpilotCarState'].vehicleState.cruiseState.enabled = True
  if blocker == 'controls': state['controlsState'].enabled = True
  if blocker == 'enabled': state['carControl'].enabled = True
  if blocker == 'steering': state['carControl'].latActive = True
  if blocker == 'acceleration': state['carControl'].longActive = True
  if blocker == 'invalid': state.valid['carControl'] = False
  if blocker == 'dead': state.alive['controlsState'] = False
  if blocker == 'stale': state.recv_time['frogpilotCarState'] = 9.
  if blocker == 'old_source': state.logMonoTime['frogpilotCarState'] = int(9e9)
  if blocker == 'future': state.logMonoTime['frogpilotCarState'] = int(11e9)
  if blocker == 'missing_device': state.alive['deviceState'] = False
  assert not disengagement_snapshot(state, 10., params)[0]


@pytest.mark.parametrize('blocker', ['legacy_packet', 'invalid_can'])
def test_reboot_requires_a_valid_vehicle_sample(blocker):
  state = State()
  car = state['frogpilotCarState'].vehicleState
  if blocker == 'legacy_packet':
    state['frogpilotCarState'] = custom.FrogPilotCarState.new_message()
  if blocker == 'invalid_can': car.canValid = False
  assert not disengagement_snapshot(state, 10., Params())[0]


def test_cruise_cancel_in_drive_waits_for_always_on_lateral_then_reboots():
  state, params = State(), Params()
  car = state['frogpilotCarState'].vehicleState
  car.gearShifter, car.standstill, car.vEgo = 'drive', False, 15.
  car.wheelSpeeds.fl = car.wheelSpeeds.fr = car.wheelSpeeds.rl = car.wheelSpeeds.rr = 15.
  control = ModelReboot(params, lambda model: model == 'new', clock=lambda: 10.)
  control.submit('new', start_thread=False)
  for i in range(11):
    now = 10. + i * .25
    state.recv_time = dict.fromkeys(state, now)
    state.logMonoTime = dict.fromkeys(state, int(now * 1e9))
    car.cruiseState.enabled = i < 2
    state['carControl'].latActive = i < 6
    ready, message = disengagement_snapshot(state, now, params)
    assert ready == (i >= 6)
    control.step(control.generation, ready, message, now)
    assert params.get_bool('DoReboot') == (i == 10)


def test_offroad_requires_fresh_device_and_matching_flags():
  state, params = State(), Params()
  state['deviceState'].started = False
  assert not disengagement_snapshot(state, 10., params)[0]
  params.data.update(IsOnroad=False, IsOffroad=True)
  assert disengagement_snapshot(state, 10., params)[0]
  assert not disengagement_snapshot(state, 12., params)[0]


@pytest.mark.parametrize('device', [True, False])
def test_offroad_reboot_blocks_without_live_cruise_evidence(device):
  state, params = State(), Params()
  for name in ('frogpilotCarState', 'carControl', 'controlsState'):
    state.valid[name] = state.alive[name] = False
    state.recv_time[name] = state.logMonoTime[name] = 0
  assert not disengagement_snapshot(state, 10., params)[0]
  state['deviceState'].started = False
  assert not disengagement_snapshot(state, 10., params)[0]
  params.data.update(IsOnroad=False, IsOffroad=True)
  assert not disengagement_snapshot(state, 12., params)[0]
  control = ModelReboot(params, lambda model: model == 'new', clock=lambda: 10.)
  if device:
    control.submit_device(start_thread=False)
  else:
    control.submit('new', start_thread=False)
  for tick in range(5):
    now = 10. + tick * .25
    control.step(control.generation, *disengagement_snapshot(state, now, params), now)
    assert not params.get_bool('DoReboot')
  assert params.get('Model') == b'old'
  assert control.status()['pending']


def test_model_is_committed_only_after_sustained_disengagement():
  params = Params()
  control = ModelReboot(params, lambda mid: mid == 'new', clock=lambda: 10.)
  control.submit('new', start_thread=False)
  generation = control.generation
  assert params.get('Model') == b'old'
  assert control.step(generation, False, 'Cruise active', 10.)
  for tick in (10.2, 10.4, 10.6, 10.8):
    assert control.step(generation, True, 'Ready', tick)
  assert params.get('Model') == b'old'
  # Re-engaging or stale data resets the entire confirmation window.
  assert control.step(generation, False, 'Steering active', 10.9)
  for tick in (11., 11.2, 11.4, 11.6, 11.8):
    assert control.step(generation, True, 'Ready', tick)
  assert not params.get_bool('DoReboot')
  assert not control.step(generation, True, 'Ready', 12.)
  assert params.get('Model') == 'new'
  assert not params.get_bool('ModelRandomizer')
  assert params.get_bool('DoReboot')
  assert control.status()['state'] == 'rebooting'


@pytest.mark.parametrize('action', ['cancel', 'timeout', 'uninstalled'])
def test_cancel_timeout_or_lost_runtime_never_changes_model(action):
  params = Params()
  installed = Mock(return_value=True)
  control = ModelReboot(params, installed, clock=lambda: 10.)
  control.submit('new', start_thread=False)
  generation = control.generation
  assert control.step(generation, True, 'Ready', 10.)
  if action == 'cancel': control.cancel()
  if action == 'uninstalled': installed.return_value = False
  if action == 'uninstalled':
    for tick in (10.2, 10.4, 10.6, 10.8):
      assert control.step(generation, True, 'Ready', tick)
  assert not control.step(generation, True, 'Ready', 130. if action == 'timeout' else 11.)
  assert params.get('Model') == b'old'
  assert not params.get_bool('DoReboot')
  assert not control.status()['pending']


def test_invalid_and_overlapping_requests_are_rejected():
  control = ModelReboot(Params(), lambda mid: mid == 'new')
  with pytest.raises(ValueError): control.submit('unknown', start_thread=False)
  with pytest.raises(ValueError): control.submit({}, start_thread=False)
  control.submit('new', start_thread=False)
  with pytest.raises(ValueError): control.submit('new', start_thread=False)


def test_reboot_write_failure_restores_model_and_randomizer():
  params = Params()
  control = ModelReboot(params, lambda _: True, clock=lambda: 10.)
  control.submit('new', start_thread=False)
  original_put_bool = params.put_bool
  def put_bool(key, value):
    if key == 'DoReboot': raise OSError('unavailable')
    original_put_bool(key, value)
  params.put_bool = put_bool
  control.step(control.generation, True, 'Ready', 10.)
  for tick in (10.2, 10.4, 10.6, 10.8):
    assert control.step(control.generation, True, 'Ready', tick)
  assert not control.step(control.generation, True, 'Ready', 11.)
  assert params.get('Model') == b'old'
  assert params.get_bool('ModelRandomizer')
  assert control.status()['state'] == 'failed'


def test_a_worker_pause_restarts_the_disengagement_confirmation_window():
  control = ModelReboot(Params(), lambda _: True, clock=lambda: 10.)
  control.submit('new', start_thread=False)
  generation = control.generation
  control.step(generation, True, 'Ready', 10.)
  control.step(generation, True, 'Ready', 10.2)
  assert control.step(generation, True, 'Ready', 20.)
  assert not control.params.get_bool('DoReboot')
  for tick in (20.2, 20.4, 20.6, 20.8):
    assert control.step(generation, True, 'Ready', tick)
  assert not control.step(generation, True, 'Ready', 21.)


def test_resubmitting_after_cancel_reuses_the_same_worker():
  control = ModelReboot(Params(), lambda _: True)
  with patch('threading.Thread.start') as start:
    control.submit('first')
    worker = control.worker
    control.cancel()
    control.submit('second')
    start.assert_called_once()
    assert control.worker is worker
    assert control.status()['model'] == 'second'


def test_http_request_only_queues_and_get_is_read_only():
  from openpilot.selfdrive.frogpilot.fleetmanager.fleet_manager import app
  control = ModelReboot(Params(), lambda mid: mid == 'new')
  with patch('openpilot.selfdrive.frogpilot.model_reboot.coordinator', return_value=control), \
       patch('threading.Thread.start') as start:
    client = app.test_client()
    assert client.get('/toadpilot/model-reboot').json['state'] == 'idle'
    assert client.post('/ragepilot/model-reboot', json={'model': 'new'}, headers={'Origin': 'https://example.com'}).status_code == 403
    start.assert_not_called()
    assert client.post('/toadpilot/model-reboot', json={'model': 'unknown'}).status_code == 400
    response = client.post('/toadpilot/model-reboot', json={'model': 'new'})
    assert response.json['pending']
    assert response.headers['Cache-Control'] == 'no-store'
    assert control.params.get('Model') == b'old'
    assert not control.params.get_bool('DoReboot')
    start.assert_called_once()
    assert not client.post('/toadpilot/model-reboot', json={'cancel': True}).json['pending']
    assert client.post('/toadpilot/model-reboot', json={'cancel': 'yes'}).status_code == 400


@pytest.mark.parametrize('device', [True, False])
@pytest.mark.parametrize('started', [True, False])
def test_reboot_waits_for_cruise_main_even_in_park(device, started):
  state, params = State(), Params()
  state['deviceState'].started = started
  params.data.update(IsOnroad=started, IsOffroad=not started)
  control = ModelReboot(params, lambda mid: mid == 'new', clock=lambda: 10.)
  if device:
    control.submit_device(start_thread=False)
  else:
    control.submit('new', start_thread=False)
  car = state['frogpilotCarState'].vehicleState
  for tick in range(17):
    now = 10. + tick * .25
    state.recv_time = dict.fromkeys(state, now)
    state.logMonoTime = dict.fromkeys(state, int(now * 1e9))
    car.cruiseState.enabled = tick < 3
    car.cruiseState.available = tick < 6
    state.alive['frogpilotCarState'] = tick != 9
    state['carControl'].longActive = tick == 11
    ready, msg = disengagement_snapshot(state, now, params)
    assert ready == (tick >= 6 and tick not in (9, 11))
    control.step(control.generation, ready, msg, now)
    assert params.get_bool('DoReboot') == (tick == 16)
    assert params.get('Model') == (b'old' if device or tick < 16 else 'new')
  assert params.get_bool('ModelRandomizer') == device


def test_device_reboot_already_off_never_prompts_for_cruise():
  state, params = State(), Params()
  ready, message = disengagement_snapshot(state, 10., params)
  assert ready and 'cruise' not in message.lower()
  control = ModelReboot(params, lambda _: False, clock=lambda: 10.)
  control.submit_device(start_thread=False)
  for tick in range(5):
    control.step(control.generation, ready, message, 10. + .25*tick)
  assert params.get_bool('DoReboot')
  assert params.get('Model') == b'old'


def test_device_request_queues_and_cannot_cancel_model():
  from openpilot.selfdrive.frogpilot.fleetmanager.fleet_manager import app
  control = ModelReboot(Params(), lambda mid: mid == 'new')
  with patch('openpilot.selfdrive.frogpilot.model_reboot.coordinator', return_value=control), patch('threading.Thread.start'):
    client = app.test_client()
    result = client.post('/reboot_device', json={})
    assert result.status_code == 202 and result.json['pending']
    assert not control.params.get_bool('DoReboot')
    assert client.post('/reboot_device', json={}).status_code == 409
    assert not client.post('/toadpilot/model-reboot', json={'cancelDevice': True}).json['pending']
    assert client.post('/toadpilot/model-reboot', json={'model': 'new'}).json['pending']
    assert client.post('/toadpilot/model-reboot', json={'cancelDevice': True}).status_code == 400
    assert control.status()['pending']
