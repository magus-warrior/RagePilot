"""A noisy, parallel pair on a straight freeway is not an exit."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_memory import drive, road
from openpilot.selfdrive.toad_modeld.apex_lines import parallel_jitter
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('case', ['parallel', 'diverging', 'steady', 'weak', 'dip'])
def test_first_width_decision(monkeypatch, side, case):
  first = []
  original = LaneMemory.follow_steady

  def follow_steady(memory, moved, width):
    first.append((frame, moved))
    return original(memory, moved, width)

  monkeypatch.setattr(LaneMemory, 'follow_steady', follow_steady)
  frame = None

  def scene(i):
    nonlocal frame
    frame = i
    # Both edges move back and forth. Keep the same five-frame medians
    # as the clean one-sided opening. The last group crosses 12 cm twice.
    jitter = 0. if case == 'steady' else (.04, -.04, .02, -.02, 0.)[i%5]
    growth = (0. if i < 45 else (.115, .13, .119, .135)[min((i-45)//5, 3)])
    if case == 'dip':
      growth = -.13 if 24 <= i < 30 else 0.
    m = road(i, side, offset=0., width=3.15+jitter, out=growth, stds=(.05, .05))
    if case == 'diverging' and i >= 41:
      line = m.laneLines[side]
      line.y = [y+(1 if side == 2 else -1)*.10*x/32. for x, y in zip(line.x, line.y)]
    if case == 'weak' and i >= 45:
      m.laneLineStds[side] = .17
    return m

  rows, a = drive(monkeypatch, scene, 69, speed=26.)
  if case in ('parallel', 'dip'):
    assert all(on and wt == 1. and reason == 'lane' for on, wt, _, reason in rows[150:])
    assert not first
    assert a.memory.left_out is None
    assert abs(rows[-1][2]) == pytest.approx(.0675 if case == 'parallel' else 0., abs=.002)
  else:
    # The original detector first selects the steady stripe on these frames.
    assert first[0] == (52 if case == 'steady' else 54, side-1)
    assert a.memory.left_out == side-1
    assert abs(rows[-1][2]) < .04


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('movement,expected', [(True, True), (False, False)])
def test_compare_same_vehicle_position(side, movement, expected):
  # The same sequence of widening fits may be paint measured from a
  # changing vehicle position, or the first view of a real exit.
  frames, history, motion = [], [], []
  for i in range(41):
    t = .05*i
    growth = .14*i/40 + (.045, -.045, .015, 0., -.015)[i%5]
    y = side*.5*growth
    history.append((t, 3.1+growth, y))
    motion.append((t, y if movement else 0.))
    frames.append((t, NS(condition='consistent', confidence=.99, max_line_std=.04, min_width_m=3., max_width_m=3.02), 0.))
  # Independent, transient motion of the other stripe before the
  # comparison window reaches the widening.
  for i, shift in ((10, .04), (11, -.04)):
    t, w, y = history[i]
    history[i] = (t, w, y+shift)
  ref = NS(road_fit=True, active=True, weight=1., hysteresis=None, frames=frames[-8:],
           previews=[(t, (.0, .02)) for t, _, _ in history], travel_history=motion, before_widths=[])
  assert parallel_jitter(ref, history, None, 25., .13) == expected
  ref.travel_history = motion[1:]
  assert not parallel_jitter(ref, history, None, 25., .13)
  ref.travel_history = motion
  ref.previews[20] = (1., (.10, .10))
  assert not parallel_jitter(ref, history, None, 25., .13)
  ref.previews[20] = (1., None)
  assert not parallel_jitter(ref, history, None, 25., .13)
