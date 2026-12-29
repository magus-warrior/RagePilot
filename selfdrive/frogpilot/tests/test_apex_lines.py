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


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('prob,std', [(.816, .283), (.717, .463), (.599, .18)])
def test_uncertain_paint_selects_continuing_line_before_pair_exits(monkeypatch, side, prob, std):
  c, cs = start(monkeypatch, side, .06)
  for i in range(200, 300):
    m = scene(i, .06, side)
    if i < 250:
      m.laneLineProbs[3-side] = prob
      m.laneLineStds[3-side] = std
    ref = step(monkeypatch, c, cs, i, m)
    assert ref.active and ref.weight == 1. and ref.runs == 1
    if i < 250:
      assert ref.lines.source == 'single' and ref.lines.side == side
      assert ref.offset == pytest.approx(.06, abs=.001)
      assert not ref.widths and ref.good == 0
  assert not ref.following_boundary and ref.good >= 8


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('veto', ['diverging', 'edge', 'direction', 'uncertain', 'shift', 'blind', 'stale', 'driver', 'feedback'])
def test_uncertain_paint_cannot_bypass_boundary_checks(monkeypatch, side, veto):
  c, cs = start(monkeypatch, side, .06)
  m = scene(200, .06, side, fork=veto=='diverging')
  m.laneLineProbs[3-side] = .717
  m.laneLineStds[3-side] = .463
  if veto == 'edge': m.roadEdgeStds[2-side] = 1.5
  if veto == 'direction': cs.leftBlinker = True
  if veto == 'uncertain': m.laneLineStds[side] = .161
  if veto == 'shift': m.laneLines[side].y = [y+.10 for y in m.laneLines[side].y]
  if veto == 'blind': cs.rightBlindspot = True
  if veto == 'driver': cs.steeringPressed = True
  ref = step(monkeypatch, c, cs, 200, m, stale=veto=='stale', returned=25 if veto=='feedback' else 0)
  assert not ref.active and not ref.following_boundary


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('visible_frames', [8, 9, 16, 26])
def test_single_reuses_real_width_after_short_pair_return(monkeypatch, side, visible_frames):
  c, cs = start(monkeypatch, side, .06)
  second_loss = 225 + visible_frames*5
  for i in range(200, second_loss+55):
    single = i < 225 or i >= second_loss
    ref = step(monkeypatch, c, cs, i, scene(i, .06, side, single=single))
    assert ref.active and ref.runs == 1 and ref.weight == 1.
    if i == 200:
      learned_at = ref.lines.learned
    if i == second_loss-1:
      assert not ref.following_boundary and ref.good >= 8
    if single:
      assert ref.lines.side == side and ref.lines.source == 'single'
      assert ref.lines.width == pytest.approx(3.3)
      assert ref.lines.learned == learned_at
      assert ref.offset == pytest.approx(.06, abs=.001)
      assert not ref.widths


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('veto', ['side', 'width', 'stale', 'signal', 'gap', 'steering', 'fork', 'feedback', 'edge'])
def test_returned_pairs_cannot_revive_unverified_width(monkeypatch, side, veto):
  c, cs = start(monkeypatch, side, .06)
  for i in range(200, 280):
    m = scene(i, .06, side, single=i < 225)
    if i >= 265 and veto == 'width':
      m = lane(i//5, .06, width=3.38)
    cs.leftBlinker = i == 270 and veto == 'signal'
    cs.steeringPressed = i == 270 and veto == 'steering'
    step(monkeypatch, c, cs, i, m, stale=i==270 and veto=='stale', returned=25 if i==270 and veto=='feedback' else 0)
  m = scene(280, .06, 3-side if veto=='side' else side, single=True, fork=veto=='fork')
  if veto == 'gap': m.frameId += 1
  if veto == 'edge': m.roadEdgeStds[2-side] = 1.5
  ref = step(monkeypatch, c, cs, 280, m)
  assert not ref.active and not ref.following_boundary


def test_one_line_and_short_pair_returns_do_not_renew_width(monkeypatch):
  c, cs = start(monkeypatch, 2, .06)
  for i in range(200, 1230):
    single = (i-200)%100 < 60
    ref = step(monkeypatch, c, cs, i, scene(i, .06, 2, single=single))
    if i == 200:
      learned_at = ref.lines.learned
    if ref.following_boundary:
      assert ref.lines.learned == learned_at
      assert ref.stamp - learned_at <= 10.
    if i < 1000:
      assert ref.active
  assert not ref.active and not ref.following_boundary


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('offset', [-.10, .10])
def test_short_fit_single_uses_measured_half_width_for_recovery(monkeypatch, side, offset):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 16.
  for i in range(250):
    previous = c.desired_curvature
    ref = step(monkeypatch, c, cs, i, scene(i, offset, side, single=i >= 200))
    assert abs(c.desired_curvature-previous)*cs.vEgo**2 <= .05001
    if i == 199:
      assert ref.active and ref.weight == 1.
      assert ref.lane_goal == pytest.approx(.49*offset, abs=.001)
    if i >= 200:
      assert ref.active and ref.lines.side == side
      assert ref.offset == pytest.approx(offset, abs=.001)
      assert ref.lane_goal == pytest.approx(offset, abs=.001)
      assert abs(ref.feedback) <= ref.LIMIT
