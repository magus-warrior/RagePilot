"""The accelerator asks for speed. Apex keeps steering the lane through a press."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_firm_bend import drive_bend, exits
from openpilot.selfdrive.frogpilot.tests.test_low_speed_apex_offline import replay
from openpilot.selfdrive.frogpilot.tests.test_ragepilot_camry import warm


def pressed(n, m, cs):
  cs.gasPressed = n >= 70


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('top', [0., .3, .8, 1.4])
def test_a_press_changes_nothing_in_the_lane(monkeypatch, sign, top):
  a, rows = drive_bend(monkeypatch, sign, top, change=pressed)
  _, plain = drive_bend(monkeypatch, sign, top)
  assert a.active and a.weight == 1. and a.runs == 1 and not exits(rows)
  assert rows == plain


@pytest.mark.parametrize('speed', [7., 16., 26.])
def test_apex_can_start_during_a_press(monkeypatch, speed):
  def hold(i, cs, m):
    cs.gasPressed = True
  run = replay(monkeypatch, [speed]*180, interrupt=hold)
  assert run == replay(monkeypatch, [speed]*180) and run[-1][0]


@pytest.mark.parametrize('veto', ['steeringPressed', 'brakePressed', 'leftBlinker', 'rightBlinker', 'steerFaultTemporary', 'laneChange', 'turn'])
def test_other_inputs_still_hand_over_during_a_press(monkeypatch, veto):
  def change(n, m, cs):
    pressed(n, m, cs)
    if n >= 80:
      if veto == 'laneChange': m.meta.laneChangeState = 'laneChangeStarting'
      elif veto == 'turn': m.meta.turnDirection = 'left'
      else: setattr(cs, veto, True)
  _, rows = drive_bend(monkeypatch, 1, .6, change=change)
  assert all(row[1] for row in rows if 60 <= row[0] < 80)
  assert not any(row[1] for row in rows if row[0] >= 80)


@pytest.mark.parametrize('mode', ['apex', 'pulse', 'carrot', 'solo'])
@pytest.mark.parametrize('gas', [False, True])
def test_only_apex_ignores_the_pedal(mode, gas):
  c, cs, _ = warm()
  c.mode, cs.gasPressed = mode, gas
  assert c._gas_veto(cs) == (gas and mode != 'apex')
