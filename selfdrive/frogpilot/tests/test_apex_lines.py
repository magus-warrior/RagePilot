"""Apex must follow a measured continuation, never an outgoing line."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


def scene(i, offset, strong, *, single=False, growth=0., fork=False):
  m = lane(i//5, offset=offset, width=3.3)
  m.roadEdges = [NS(x=[0., 40.], y=[x, x]) for x in (-5., 5.)]
  m.roadEdgeStds = [.05, .05]
  other = 3-strong
  if single:
    m.laneLineProbs[other] = .32
  sign = 1. if strong == 1 else -1.
  line = m.laneLines[other]
  line.y = [y+sign*(growth + (.015*x if fork else 0.)) for x, y in zip(line.x, line.y)]
  return m


def start(monkeypatch, side, offset=0.):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'smooth')
  c, cs = setup_mode('apex')
  cs.vEgo = 29.
  for i in range(200):
    step(monkeypatch, c, cs, i, scene(i, offset, side))
  assert c.camry_lane.active and c.camry_lane.weight == 1.
  return c, cs


def step(monkeypatch, c, cs, i, model, **kwargs):
  c.desired_curvature = tick(monkeypatch, c, cs, i, model, **kwargs)
  record(c, i)
  return c.camry_lane


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('offset', [-.06, .06])
def test_single_tracks_in_both_directions_and_returns(monkeypatch, side, offset):
  c, cs = start(monkeypatch, side, offset)
  observer = c.camry_lane.observer
  for i in range(200, 360):
    ref = step(monkeypatch, c, cs, i, scene(i, offset, side, single=i<300))
    assert ref.active and ref.weight == 1. and ref.runs == 1
    assert ref.observer is observer
    if i < 300:
      assert ref.lines.source == 'single' and ref.lines.side == side
      assert ref.offset == pytest.approx(offset, abs=.001)
      assert ref.lane_goal*offset > 0.
  assert not ref.following_boundary and ref.good >= 8
  assert ref.lines.counts['single'] >= 100


@pytest.mark.parametrize('side', [1, 2])
def test_widening_keeps_the_continuing_edge(monkeypatch, side):
  c, cs = start(monkeypatch, side)
  for i in range(200, 390):
    m = scene(i, 0., side, growth=min(.72, .04*(1+(i-200)//5)))
    # The departing marking can be brighter. It must not pull us over.
    m.laneLineProbs[3-side] = .995
    ref = step(monkeypatch, c, cs, i, m)
    assert ref.active and ref.runs == 1
    if i>=230:
      assert ref.lines.source == 'widening' and ref.lines.side == side
      assert abs(ref.offset) < .01
  assert ref.lines.width == pytest.approx(3.3)
  assert ref.lines.counts['widening'] > 100


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('veto', ['driver', 'signal', 'feedback', 'blind', 'weak', 'stale', 'junction', 'edge', 'fork', 'loss', 'brake'])
def test_boundary_veto_before_command(monkeypatch, side, veto):
  c, cs = start(monkeypatch, side)
  for i in range(200, 220):
    ref = step(monkeypatch, c, cs, i, scene(i, 0., side, single=True))
  assert ref.following_boundary and ref.active
  m = scene(220, 0., side, single=True, fork=veto=='fork')
  if veto == 'driver': cs.steeringPressed = True
  if veto == 'signal': cs.leftBlinker = True
  if veto == 'blind': cs.rightBlindspot = True
  if veto == 'brake': cs.brakePressed = True
  if veto == 'weak': m.laneLineProbs[side] = .6
  if veto == 'junction': c.no_junction_until = 0.
  if veto == 'edge': m.roadEdgeStds[2-side] = 1.5
  if veto == 'loss': m.frameId += 2
  step(monkeypatch, c, cs, 220, m, stale=veto=='stale', returned=25 if veto=='feedback' else 0)
  assert not ref.active and not ref.holding and not ref.following_boundary


@pytest.mark.parametrize('side', [1, 2])
def test_split_at_either_boundary_is_not_a_wide_corridor(monkeypatch, side):
  c, cs = start(monkeypatch, side)
  m = scene(200, 0., side, growth=.16, fork=True)
  m.laneLineProbs[3-side] = 1.
  ref = step(monkeypatch, c, cs, 200, m)
  assert not ref.active and not ref.following_boundary


def test_no_inferred_target_without_width_history(monkeypatch):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'smooth')
  c, cs = setup_mode('apex')
  cs.vEgo = 29.
  for i in range(180):
    ref = step(monkeypatch, c, cs, i, scene(i, .06, 1, single=True))
    assert not ref.active and not ref.following_boundary
