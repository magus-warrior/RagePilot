"""Apex through a firm bend on two clear lines, and the handover when it ends."""
import pytest

from openpilot.selfdrive.controls.lib.ragepilot_camry import LaneMidpointController
from openpilot.selfdrive.frogpilot.tests.test_apex_curve_prediction import controller
from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import record, tick
from openpilot.selfdrive.toad_modeld.path_recovery import CamryCenteringFeedback

V = 29.


def bend_at(t, top, over=1.2):
  u = min(1., max(0., (t-1.5)/over))
  return top*u*u*(3.-2.*u)


def drive_bend(monkeypatch, sign=1, top=1.4, frames=120, model=0., change=None, moving=None, over=1.2):
  """Follow a road that bends from straight to top m/s². change edits each camera view.

  By default the wheel is exact and the lines stay put whatever it does.
  Pass a list as moving for a wheel that lags .08 s plus .30 s and lines
  that move with the car. It receives the offset at each tick.
  """
  c, cs, a = controller(monkeypatch, V)
  rows = []
  offset = rate = 0.
  asked = [0.]*8
  for n in range(frames):
    k = sign*bend_at(n*.05, top, over)/V**2
    m = road(n, width=3.15, offset=0., near=.99, other=.99, stds=(.04, .04))
    for line in (*m.laneLines[1:3], *m.roadEdges):
      line.y = [y+.5*k*x*x for x, y in zip(line.x, line.y)]
    if moving is not None:
      for line in (*m.laneLines[1:3], *m.roadEdges):
        line.y = [y+offset+rate*x/V for x, y in zip(line.x, line.y)]
    m.position.y = [-.04+.5*k*x*x+offset*min(1., x/60.) for x in m.position.x]
    m.action.desiredCurvature = k+sign*model*(n >= 60)/V**2
    if change:
      change(n, m, cs)
    for i in range(5*n, 5*n+5):
      if moving is None:
        c.curvature = c.desired_curvature
      else:
        asked.append(c.desired_curvature)
        c.curvature += .01/.30*(asked[-9]-c.curvature)
        rate += .01*(k-c.curvature)*V**2
        offset += .01*rate
        moving.append(offset)
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
      rows.append((n, a.active, a.reason, c.desired_curvature*V**2*sign, m.action.desiredCurvature*V**2*sign, a.easing*sign))
  return a, rows


def exits(rows):
  return [(y[0], y[2]) for x, y in zip(rows, rows[1:]) if x[1] and not y[1]]


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('top', [1.0, 1.2, 1.4, 1.55])
def test_two_clear_lines_hold_through_the_bend(monkeypatch, sign, top):
  a, rows = drive_bend(monkeypatch, sign, top)
  assert a.active and a.weight == 1. and a.runs == 1 and not exits(rows)
  # The wheel turns ahead of the bend here and the lines never answer, which
  # reads as up to ApexObserver.TURN_MAX more road turn.
  assert top-.08 <= rows[-1][3] <= top+.11


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('top, peak', [(1.0, .28), (1.2, .43), (1.4, .70)])
def test_a_moving_car_holds_the_bend_and_settles(monkeypatch, sign, top, peak):
  moving = []
  a, rows = drive_bend(monkeypatch, sign, top, moving=moving, over=3., frames=180)
  assert a.active and a.runs == 1 and not exits(rows)
  assert max(map(abs, moving)) < peak
  assert abs(moving[-1]) < .09
  assert rows[-1][3] == pytest.approx(top, abs=.08)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('case', ['sharper', 'faint', 'vague', 'vague_from_start'])
def test_bend_still_hands_over_without_support(monkeypatch, sign, case):
  def change(n, m, cs):
    if case == 'faint' and n >= 70:
      m.laneLineProbs[1] = .55
    if case == 'vague' and n >= 70 or case == 'vague_from_start':
      m.laneLineStds[1] = .30 if case == 'vague' else .16
  _, rows = drive_bend(monkeypatch, sign, 2.1 if case == 'sharper' else 1.4, change=change)
  first = exits(rows)[0]
  assert first[1] in ('bend', 'turn', 'disagreement')
  if case in ('faint', 'vague'):
    assert first[0] <= 73


@pytest.mark.parametrize('sign', [-1, 1])
def test_driver_gets_the_wheel_at_once(monkeypatch, sign):
  def change(n, m, cs):
    cs.steeringPressed = n >= 70
  a, rows = drive_bend(monkeypatch, sign, change=change)
  assert exits(rows) == [(70, 'excluded')]
  assert all(row[5] == 0. and not row[1] for row in rows if row[0] >= 70)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('moved', [-1, 1])
@pytest.mark.parametrize('kind', ['lean', 'fork'])
def test_camera_lean_is_not_a_split(monkeypatch, sign, moved, kind):
  sides = []
  def change(n, m, cs):
    grown = .18*min(1., max(0., (n-62)/25.))
    for side, line in zip((-1, 1), m.laneLines[1:3]):
      if side == moved:
        if kind == 'lean':
          line.y = [y+side*grown for y in line.y]
        else:
          line.y = [y+side*max(0., .12*((n-62)*.05+x/V)) for x, y in zip(line.x, line.y)]
  a, rows = drive_bend(monkeypatch, sign, 1.2, frames=105, change=change)
  if kind == 'lean':
    assert a.active and a.memory.left_out is None and not exits(rows)
  else:
    assert exits(rows) and exits(rows)[0][0] >= 50


@pytest.mark.parametrize('top, limit', [(.4, .80), (1.4, .95)])
def test_only_a_firm_bend_raises_the_feedback_range(monkeypatch, top, limit):
  c = []
  monkeypatch.setattr(LaneMidpointController, '_ease_out', lambda self, selected, previous, speed, tracked, f, now: c.append(f) or selected)
  a, _ = drive_bend(monkeypatch, 1, top)
  assert a.active and c[-1].max_steer == limit


def test_lean_check_leaves_ordinary_bends_alone(monkeypatch):
  a, _ = drive_bend(monkeypatch, 1, .7)
  a.previews.extend([(t, (0., 0.)) for t, *_ in a.widths])
  assert a.active and not a._leaning(list(a.widths), .15, V)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('gap', [-.35, .35])
def test_handover_closes_the_gap_steadily(monkeypatch, sign, gap):
  def change(n, m, cs):
    if n >= 80:
      m.laneLineProbs[1], m.laneLineStds[1] = .5, .5
  a, rows = drive_bend(monkeypatch, sign, model=gap, change=change)
  start = next(i for i, (x, y) in enumerate(zip(rows, rows[1:])) if x[1] and not y[1])+1
  before = rows[start-1][3]-rows[start][4]
  assert abs(before) > .15
  steps = [abs(y[3]-x[3]) for x, y in zip(rows[start-1:], rows[start:start+70]) if x[4] == y[4]]
  # 1 m/s³, where the curvature limit alone allowed 5.
  assert max(steps) <= .0125
  left = [row[3]-row[4] for row in rows[start:start+70]]
  assert all(abs(q) <= abs(p)+1e-9 and q*p >= -1e-12 for p, q in zip(left, left[1:]))
  assert abs(left[55]) < 1e-6


@pytest.mark.parametrize('sign', [-1, 1])
def test_model_looking_into_the_bend_is_not_a_conflict(sign):
  lane = LaneMidpointController(observer=True)
  lane.memory.firm = True
  lane.frames.append((0., None, sign*1.2/V**2))
  assert lane._unexplained(sign*.4, sign*1.1, V) == 0.
  assert lane._unexplained(sign*.4, sign*1.5, V) == pytest.approx(.3)
  # Opposite sides, one stripe or no bend ahead keep the plain difference.
  assert lane._unexplained(-sign*.2, sign*.6, V) == pytest.approx(.8)
  lane.memory.firm = False
  assert lane._unexplained(sign*.4, sign*1.1, V) == pytest.approx(.7)


@pytest.mark.parametrize('steer, kept', [(.79, True), (.90, True), (-.93, True), (.96, False), (-1., False)])
def test_feedback_range_covers_a_firm_bend(steer, kept):
  f = CamryCenteringFeedback()
  f.record(1., steer, True)
  assert (f.latest is not None) is (abs(steer) < .8)
  f.max_steer = f.FIRM_STEER
  f.record(1., steer, True)
  assert (f.latest is not None) is kept
