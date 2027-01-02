"""Decisions on the first widening, first bend and first returning pair."""
from math import pi, sin

import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import record, setup_mode, tick
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory


def controller(monkeypatch, speed):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = speed
  return c, cs, c.camry_lane


def drive(monkeypatch, c, cs, m, **kwargs):
  for i in range(5*m.frameId, 5*m.frameId+5):
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, **kwargs)
    record(c, i)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('rate, symmetric', [(.114, False), (.114, True), (.20, False)])
def test_opening_across_the_moving_car(monkeypatch, sign, rate, symmetric):
  v = 21.
  c, cs, a = controller(monkeypatch, v)
  for n in range(-25, 43):
    m = road(n+25, width=3.454, offset=0.)
    def travel(x):
      return -sign*.09*(n*.05+x/v)

    for side, line in zip((-1, 1), m.laneLines[1:3]):
      share = .5 if symmetric else float(side == sign)
      line.y = [y+travel(x)+side*share*rate*max(0., n*.05+x/v) for x, y in zip(line.x, line.y)]
    m.position.y = [travel(x)*min(1., x/(1.25*v)) for x in m.position.x]
    drive(monkeypatch, c, cs, m)
    if a.memory.left_out is not None:
      assert not symmetric and a.memory.left_out == int(sign > 0)
      assert n == (24 if rate == .114 else -6)
      return
  assert symmetric and a.active and a.runs == 1


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('kind', ['outlier', 'real', 'conflict', 'uncertain', 'feedback', 'driver'])
def test_first_bend_decision(monkeypatch, sign, kind):
  v = 31.7
  c, cs, a = controller(monkeypatch, v)
  c.curvature = c.desired_curvature = sign*.84/v**2
  exits = []
  for n in range(55):
    high = n >= 25 and (n-25)%10 < 2
    m = road(n, width=3.25, offset=0., near=.99, other=.99)
    for j, line in enumerate(m.laneLines[1:3]):
      real = high and (kind == 'real' or (kind == 'conflict' and j == 1))
      k = sign*(.87 if real else .83)/v**2
      delta = sign*.04*32**2/(8.*v**2) if high and not real else 0.
      line.y = [y+.5*k*x*x-(delta if x == 16 else 0.) for x, y in zip(line.x, line.y)]
    if kind == 'uncertain':
      m.laneLineStds[1] = .16
    m.position.y = [-.04+.5*sign*.84*x*x/v**2 for x in m.position.x]
    m.action.desiredCurvature = c.curvature
    cs.steeringPressed = n == 25 and kind == 'driver'
    drive(monkeypatch, c, cs, m, stale=n == 25 and kind == 'feedback')
    if n == 24:
      assert a.active and a.weight == 1.
    if n >= 25 and not a.active:
      exits.append((n, a.reason))
    if kind == 'outlier' and n >= 25:
      assert a.weight == 1. and a.runs == 1
  # Two precise lines follow a bend past .85 m/s². The same bend on a
  # less certain line still hands over on its first view.
  if kind in ('outlier', 'real', 'conflict'):
    assert not exits
  elif kind in ('feedback', 'driver'):
    assert exits[0][0] == 25
  else:
    assert exits[0] == (26, 'bend')


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('veto', [None, 'uncertain', 'transient', 'driver'])
def test_narrower_pair_after_one_stripe(monkeypatch, sign, veto):
  v = 11.
  c, cs, a = controller(monkeypatch, v)
  side = 1 if sign == 1 else 2
  k = -sign*.12/v**2
  c.curvature = c.desired_curvature = k
  for n in range(43):
    pair = n >= 40 and (n < 42 or veto != 'transient')
    m = road(n, side, width=3.10 if pair else 3.49, offset=.31*sign if pair else 0., other=.95 if n < 20 or pair else .01)
    for line in m.laneLines[1:3]+[m.position]:
      line.y = [y+.5*k*x*x for x, y in zip(line.x, line.y)]
    m.action.desiredCurvature = k
    if pair and veto == 'uncertain':
      m.laneLineStds[side] = .19
    cs.steeringPressed = n == 42 and veto == 'driver'
    drive(monkeypatch, c, cs, m)
    if n == 39:
      assert a.active and a.lines.side == 3-side
    if n == 41:
      assert a.estimate*sign < .10
  if veto == 'driver':
    assert not a.active and not a.holding
  elif veto:
    assert a.estimate*sign < .13
  else:
    assert a.active and a.estimate*sign > .20
    assert a.lane_goal*sign > 0.


@pytest.mark.parametrize('sign', [-1, 1])
def test_single_stripe_bow_and_real_turn(sign):
  v = 25.
  mem = LaneMemory()
  for n in range(24):
    side = 1 if sign == 1 else 2
    m = road(n, side, offset=0., other=.01 if n >= 8 else .95)
    if n == 8:
      mem.follow_steady(side-1, 3.2)
    for line in m.laneLines[1:3]:
      bow = sign*.024 if 16 <= n < 22 else 0.
      k = sign*.35/v**2 if n >= 22 else 0.
      line.y = [y+.5*k*x*x+bow*sin(2.*pi*x/(v*1.25)) for x, y in zip(line.x, line.y)]
    mem.update(m, v, n*.05, None, 3.2)
    assert mem.reason is None
    if 16 <= n < 22:
      frame = mem.recent[-1][1]
      assert abs(frame.road_curvature*v**2) < .015
      assert abs(frame.lane_slope*v) < .01
    if n >= 22:
      assert mem.recent[-1][1].road_curvature*v**2 == pytest.approx(sign*.35, abs=.004)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('kind', ['delivered', 'unwind', 'easing', 'weak', 'coast', 'tightening', 'gap', 'opposite'])
def test_wheel_and_unwind_prediction(sign, kind):
  from openpilot.selfdrive.toad_modeld.apex_observer import ApexObserver
  from openpilot.selfdrive.toad_modeld.path_recovery import LaneGeometry

  v, now = 31.7, 8.
  obs = ApexObserver()
  frame = LaneGeometry(valid=True, condition='coast' if kind == 'coast' else 'consistent', max_line_std=.08,
                       confidence=.75 if kind == 'weak' else .98, road_curvature=sign*.7/v**2)
  frames = [(now-.05*i, frame, sign*.2/v**2) for i in (2, 1, 0)]
  if kind == 'gap':
    frames[0] = now-.20, frame, frames[0][2]
  wheel = sign*{'delivered': .78, 'easing': .62}.get(kind, .7)
  obs.update(now, now, v, wheel, 0., 0., frames, trusted=kind != 'coast', restart=True, remember=1., push_limit=.12)
  start = now-obs.lead
  arrival = {'delivered': .7, 'easing': .62, 'tightening': .80, 'opposite': -.05}.get(kind, .5)
  obs.arcs.clear()
  obs.arcs.extend([(start, sign*.7/v**2), (start+obs.DELAY, sign*arrival/v**2)])
  obs.commands.extend((now-.01*i, sign*.7) for i in range(25, 0, -1))
  _, rate, goal = obs.predict(now, v, sign*.7/v**2, wheel)
  if kind == 'delivered':
    assert sign*rate == pytest.approx(-.02)
    assert sign*goal == pytest.approx(.62)
  elif kind == 'unwind':
    assert sign*goal == pytest.approx(.30)
  else:
    assert sign*goal == pytest.approx(arrival)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('uncertain', [False, True])
def test_first_position_on_continuing_stripe(monkeypatch, sign, uncertain):
  v = 21.
  c, cs, a = controller(monkeypatch, v)
  corrections = []
  update = a.observer.update

  def capture(*args, **kwargs):
    shift = kwargs.get('reference_shift', 0.)
    if shift:
      corrections.append((a.frame, shift))
    return update(*args, **kwargs)

  monkeypatch.setattr(a.observer, 'update', capture)
  for n in range(-25, 30):
    m = road(n+25, width=3.454, offset=0.)
    for side, line in zip((-1, 1), m.laneLines[1:3]):
      line.y = [y-sign*.09*(n*.05+x/v)+side*(side == sign)*.114*max(0., n*.05+x/v) for x, y in zip(line.x, line.y)]
    m.position.y = [-sign*.09*(n*.05+x/v)*min(1., x/(1.25*v)) for x in m.position.x]
    if n == 25 and uncertain:
      m.laneLineStds[1 if sign > 0 else 2] = .18
    drive(monkeypatch, c, cs, m)
    if n == 24:
      assert a.active and a.memory.left_out == int(sign > 0)
    if n == 25 and not uncertain:
      assert abs(a.estimate-a.frames[-1][1].lane_offset) < .04
  if uncertain:
    assert not corrections
  else:
    assert len(corrections) == 1
    frame, delta = corrections[0]
    assert frame == 50 and -.12 <= sign*delta <= -.04
