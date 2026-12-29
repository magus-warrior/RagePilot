"""Apex steers away from one reliable marking without a prior two-line lock."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_lines import step
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, setup_mode

XS = [0., 5., 10., 20., 40.]


def scene(i, side, distance=1.15, *, edge=4.4, spread=.86, prob=.95, weak=.17, width=3.65, fork=0.):
  """side 1 shows the left marking, side 2 the right."""
  m = lane(i//5, offset=0., width=3.3)
  sign = 1. if side == 1 else -1.
  line = lambda y, bend=0.: NS(x=XS, y=[sign*(y+bend*x)-.04 for x in XS])
  m.laneLines[side] = line(-distance)
  m.laneLines[3-side] = line(width-distance, fork)
  m.position = NS(x=XS, y=[0.]*5)
  m.laneLineProbs[side], m.laneLineProbs[3-side] = prob, weak
  m.laneLineStds[side], m.laneLineStds[3-side] = .085, .65
  m.roadEdges = [None, None]
  m.roadEdges[2-side], m.roadEdges[side-1] = line(edge), line(-3.)
  m.roadEdgeStds = [1.2, 1.2]
  m.roadEdgeStds[2-side] = spread
  return m


def begin(monkeypatch):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'smooth')
  c, cs = setup_mode('apex')
  cs.vEgo = 14.
  return c, cs


@pytest.mark.parametrize('side', [1, 2])
def test_marking_alone_supplies_the_target(monkeypatch, side):
  c, cs = begin(monkeypatch)
  for i in range(260):
    # Edge uncertainty is noisy on the recording. One frame cannot decide.
    ref = step(monkeypatch, c, cs, i, scene(i, side, spread=1.15 if i//5 % 4 == 0 else .82))
    if i < 90:
      assert not ref.active
  assert ref.active and ref.runs == 1 and ref.lines.source == 'single' and ref.lines.side == side
  assert ref.weight == 1.
  assert ref.offset*(1 if side == 1 else -1) == pytest.approx(.395, abs=.01)
  assert c.desired_curvature*(1 if side == 1 else -1) > 0.


@pytest.mark.parametrize('side', [1, 2])
def test_limited_room_gives_a_smaller_correction(monkeypatch, side):
  targets = []
  for edge in (4.4, 2.30, 1.95):
    c, cs = begin(monkeypatch)
    for i in range(200):
      ref = step(monkeypatch, c, cs, i, scene(i, side, edge=edge, spread=.18, width=3.3))
    targets.append(abs(ref.offset) if ref.active else 0.)
  assert targets[0] == pytest.approx(.395, abs=.01)
  assert targets[1] == targets[0] or .06 <= targets[1] < targets[0]
  # Span 3.10 m less body, reserve and uncertainty still leaves room.
  # A genuinely closed side leaves none.
  c, cs = begin(monkeypatch)
  for i in range(200):
    ref = step(monkeypatch, c, cs, i, scene(i, side, edge=1.30, spread=.18, width=3.3))
  assert not ref.active


@pytest.mark.parametrize('side', [1, 2])
def test_uncertain_room_shrinks_then_refuses(monkeypatch, side):
  got = []
  for spread in (.86, .95, 1.25):
    c, cs = begin(monkeypatch)
    for i in range(200):
      ref = step(monkeypatch, c, cs, i, scene(i, side, edge=4.3, spread=spread))
    got.append(abs(ref.offset) if ref.active else 0.)
  assert got[0] > .35 and got[0] > got[1] > 0. and got[2] == 0.


@pytest.mark.parametrize('side', [1, 2])
def test_never_steers_toward_the_marking(monkeypatch, side):
  c, cs = begin(monkeypatch)
  for i in range(200):
    ref = step(monkeypatch, c, cs, i, scene(i, side, distance=1.62))
    assert not ref.active
  c, cs = begin(monkeypatch)
  for i in range(320):
    ref = step(monkeypatch, c, cs, i, scene(i, side, distance=1.15 if i < 200 else min(1.62, 1.15+.02*(i//5-39))))
    if ref.active:
      assert ref.offset*(1 if side == 1 else -1) >= 0.
  assert ref.active


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('veto', ['driver', 'signal', 'blind', 'brake', 'junction', 'stale', 'loss', 'weak', 'edge', 'fork', 'paint'])
def test_vetoes_before_command(monkeypatch, side, veto):
  c, cs = begin(monkeypatch)
  for i in range(200):
    ref = step(monkeypatch, c, cs, i, scene(i, side))
  assert ref.active
  m = scene(200, side)
  if veto == 'driver': cs.steeringPressed = True
  if veto == 'signal': cs.leftBlinker = True
  if veto == 'blind': cs.rightBlindspot = True
  if veto == 'brake': cs.brakePressed = True
  if veto == 'junction': c.no_junction_until = 0.
  if veto == 'loss': m.frameId += 2
  if veto == 'weak': m = scene(200, side, prob=.55)
  if veto == 'edge': m = scene(200, side, edge=1.4)
  if veto == 'fork': m = scene(200, side, fork=.05)
  if veto == 'paint': m = scene(200, side, width=2.5)
  step(monkeypatch, c, cs, 200, m, stale=veto == 'stale')
  assert not ref.active and not ref.following_boundary


@pytest.mark.parametrize('side', [1, 2])
def test_missed_return_recovers_and_persistent_weakness_releases(monkeypatch, side):
  c, cs = begin(monkeypatch)
  for i in range(200):
    ref = step(monkeypatch, c, cs, i, scene(i, side))
  for i in range(200, 206):
    step(monkeypatch, c, cs, i, scene(i, side), returned=25 if i == 200 else 0)
  assert ref.active or ref.holding or ref.reason != 'line_lost'
  for i in range(206, 260):
    step(monkeypatch, c, cs, i, scene(i, side))
  assert ref.active
  for i in range(260, 300):
    step(monkeypatch, c, cs, i, scene(i, side, prob=.65))
  assert not ref.active


@pytest.mark.parametrize('side', [1, 2])
def test_two_lines_resume_midpoint(monkeypatch, side):
  c, cs = begin(monkeypatch)
  for i in range(200):
    ref = step(monkeypatch, c, cs, i, scene(i, side))
  for i in range(200, 330):
    m = scene(i, side, distance=1.45, weak=.96, width=3.3)
    m.laneLineStds[1:3] = [.08, .08]
    step(monkeypatch, c, cs, i, m)
  assert ref.active and not ref.following_boundary and ref.good >= 8
  assert abs(ref.offset) == pytest.approx(.20, abs=.02)
