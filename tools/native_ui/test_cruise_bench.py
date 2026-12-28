from cereal import car
from openpilot.tools.native_ui.cruise_bench import CamryBench
import pytest


def test_stock_reversion():
  b = CamryBench()
  assert b.helper.v_cruise_kph == 80.5
  b.options.speed_limit_controller = False
  b.tick()
  assert b.helper.v_cruise_kph == pytest.approx(96.56064)


def test_split_max_and_handoff():
  b = CamryBench()
  assert b.request(47, 'mph', 0) == 'disable'
  assert b.answer(True, 1) == 'set'
  for _ in range(100):
    b.tick()
    assert b.helper.v_cruise_kph == 80.5
  assert b.answer(False, 3) == 'cancelled'
  assert b.helper.v_cruise_kph == 80.5
  assert b.request(47, 'mph', 4) == 'set'
  assert b.answer(True, 5) == 'applied'
  for _ in range(500):
    b.tick()
    assert b.helper.v_cruise_kph == 75.6
    assert b.cs.cruiseState.speed == pytest.approx(26.8224)
  assert b.answer(True, 6) == 'cancelled'
  b.cs.buttonEvents = [car.CarState.ButtonEvent(type='decelCruise',pressed=True)]
  b.tick()
  assert b.source == 'car' and b.manual is None
  assert b.helper.v_cruise_kph == pytest.approx(96.56064)
  b.cs.cruiseState.speed = b.cs.cruiseState.speedCluster = 20.
  b.tick()
  assert b.manual is None
  assert b.helper.v_cruise_kph == 72.


@pytest.mark.parametrize('reason', ['gasPressed','brakePressed','standstill','wheel','stale','expired','stock','disabled'])
def test_interrupted(reason):
  b = CamryBench()
  assert b.request(57, 'mph', 0) == 'disable'
  assert b.answer(True, 1) == 'set'
  if reason == 'wheel':
    b.cs.buttonEvents = [car.CarState.ButtonEvent(type='accelCruise',pressed=True)]
  elif reason == 'stale':
    b.cs.canValid = False
  elif reason == 'disabled':
    b.cs.cruiseState.enabled = False
  elif reason == 'stock':
    b.cs.cruiseState.speed = 22.
  elif reason != 'expired':
    setattr(b.cs,reason,True)
  assert b.answer(True, 9 if reason=='expired' else 2) == 'cancelled'
  assert b.pending is None
  if reason not in ('disabled','wheel','stock'):
    assert b.helper.v_cruise_kph <= 80.5


def test_hal_transcript():
  import json
  from pathlib import Path
  import shutil
  import subprocess
  if not shutil.which('node'):
    pytest.skip('Browser integration needs Node and jsdom 24')
  script = Path(__file__).with_name('cruise_transcript.cjs')
  steps = json.loads(subprocess.check_output(['node', script, 'Hey Hal set cruise to forty-seven', 'yes', 'yes']))
  b = CamryBench()
  assert steps[0]['question'] == 'Speed Limit Controller is on. Turn it off first?'
  value, unit = steps[1]['question'].removeprefix('Set cruise to ').removesuffix('?').split()
  assert (value, unit) == ('47', 'mph')
  assert b.request(int(value), unit, 0) == 'disable'
  assert b.answer(True, 1) == 'set'
  assert 'MAX 50 mph · Limiter off' in steps[1]['state']
  assert b.helper.v_cruise_kph == 80.5
  assert b.answer(True, 2) == 'applied'
  assert steps[2]['question'] is None and 'MAX 47 mph' in steps[2]['state']
  assert b.helper.v_cruise_kph == 75.6


@pytest.mark.parametrize('event', ['accelCruise', 'decelCruise', 'controller', 'stock'])
def test_voice_handoff(event):
  b = CamryBench()
  b.options.speed_limit_controller = False
  assert b.request(50, 'mph', 0) == 'set'
  assert b.answer(True, 1) == 'applied'
  assert b.source == 'voice'
  assert b.helper.v_cruise_kph == 80.5
  if event == 'controller':
    b.options.speed_limit_controller = True
  elif event == 'stock':
    b.cs.cruiseState.speed = b.cs.cruiseState.speedCluster = 25.
  else:
    b.cs.buttonEvents = [car.CarState.ButtonEvent(type=event, pressed=True)]
  b.tick()
  assert b.manual is None
  assert b.source == ('controller' if event == 'controller' else 'car')
  assert b.helper.v_cruise_kph == pytest.approx(80.5 if event == 'controller' else b.stock * 3.6)
  b.cs.buttonEvents = []
  b.options.speed_limit_controller = False
  b.tick()
  assert b.source == 'car'
  assert b.helper.v_cruise_kph == pytest.approx(b.stock * 3.6)
