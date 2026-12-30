"""Apex keeps steering from one remembered lane while measurements fade, move or disappear."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_clearance import begin, scene, step
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


def road(frame, side=1, *, offset=.10, width=3.2, near=.95, other=.95, stds=(.06, .06), out=0., edges=True):
  """side is the marking that changes. out moves it away from the lane."""
  m = lane(frame, offset, width=width)
  m.laneLineProbs[side], m.laneLineProbs[3-side] = other, near
  m.laneLineStds[side], m.laneLineStds[3-side] = stds
  sign = 1. if side == 2 else -1.
  m.laneLines[side].y = [y+sign*out for y in m.laneLines[side].y]
  if edges:
    from types import SimpleNamespace as NS
    m.roadEdges = [NS(x=m.laneLines[1].x, y=[y+s*(width/2+1.6) for y in [offset-.04]*len(m.laneLines[1].x)]) for s in (-1., 1.)]
    m.roadEdgeStds = [.2, .2]
  return m


def drive(monkeypatch, make, frames, speed=17., after=None):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = speed
  rows = []
  for i in range(5*frames):
    if after and i >= 5*40:
      after(c, cs)
    m = make(i//5)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    a = c.camry_lane
    rows.append((a.active, a.weight, a.frames[-1][1].lane_offset if a.active else None, a.reason))
  return rows, c.camry_lane


@pytest.mark.parametrize('side', [1, 2])
def test_locks_on_within_half_a_second(monkeypatch, side):
  rows, _ = drive(monkeypatch, lambda f: road(f, side), 20)
  assert next(i for i, r in enumerate(rows) if r[0]) <= 50
  assert rows[-1][1] == 1.


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('prob', [.05, .3, .55, .75])
def test_one_marking_fades_without_a_release_or_step(monkeypatch, side, prob):
  rows, a = drive(monkeypatch, lambda f: road(f, side, other=.95 if f < 40 else prob), 90)
  assert all(r[0] and r[1] == 1. for r in rows[200:])
  assert max(abs(r[2]-.10) for r in rows[200:]) < .02


@pytest.mark.parametrize('side', [1, 2])
def test_short_gap_in_both_markings_is_bridged_then_released(monkeypatch, side):
  gap = lambda n: lambda f: road(f, side, near=.02, other=.02) if 40 <= f < 40+n else road(f, side)
  rows, _ = drive(monkeypatch, gap(5), 70)
  assert all(r[0] for r in rows[200:])
  rows, _ = drive(monkeypatch, gap(40), 78)
  end = next(i for i, r in enumerate(rows) if i >= 200 and not r[0])
  assert end <= 200+5*26  # authority fades over 1.2 s of missing paint


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('rate', [.005, .01, .02, .04])
def test_split_keeps_the_steady_marking(monkeypatch, side, rate):
  rows, a = drive(monkeypatch, lambda f: road(f, side, out=min(1.2, rate*max(0, f-40))), 100)
  assert all(r[0] for r in rows[200:])
  assert max(abs(r[2]-.10) for r in rows[200:]) <= .11
  assert abs(rows[-1][2]-.10) <= .03


@pytest.mark.parametrize('side', [1, 2])
def test_two_clear_markings_outrank_an_old_width(monkeypatch, side):
  rows, a = drive(monkeypatch, lambda f: road(f, side, width=2.9 if f < 40 else 3.4, other=.95 if f < 40 or f > 60 else .2), 90)
  assert a.active and abs(rows[-1][2]-.10) < .02


@pytest.mark.parametrize('one_line', [False, True])
@pytest.mark.parametrize('veto', ['driver', 'brake', 'signal', 'junction'])
def test_driver_and_junction_release_at_once(monkeypatch, one_line, veto):
  def after(c, cs):
    if veto == 'driver': cs.steeringPressed = True
    if veto == 'brake': cs.brakePressed = True
    if veto == 'signal': cs.leftBlinker = True
    if veto == 'junction': c.no_junction_until = 0.
  rows, _ = drive(monkeypatch, lambda f: road(f, 1, other=.95 if f < 30 or not one_line else .1), 42, after=after)
  assert rows[199][0] and not any(r[0] for r in rows[200:])


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('veto', ['edge', 'stale'])
def test_one_marking_vetoes(monkeypatch, side, veto):
  c, cs = begin(monkeypatch)
  for i in range(200):
    ref = step(monkeypatch, c, cs, i, scene(i, side))
  assert ref.active
  m = scene(200, side, edge=1.4) if veto == 'edge' else scene(200, side)
  step(monkeypatch, c, cs, 200, m, stale=veto == 'stale')
  assert not ref.active


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('one_line', [False, True])
@pytest.mark.parametrize('blind', ['leftBlindspot', 'rightBlindspot'])
def test_blind_spot_never_changes_lane_keeping(monkeypatch, side, one_line, blind):
  make = lambda f: road(f, side, other=.95 if f < 30 or not one_line else .1)
  clear, _ = drive(monkeypatch, make, 70)
  beside, _ = drive(monkeypatch, make, 70, after=lambda c, cs: setattr(cs, blind, True))
  assert beside[-1][0] and beside == clear


@pytest.mark.parametrize('side', [1, 2])
def test_one_noisy_edge_frame_does_not_release_a_lone_marking(monkeypatch, side):
  c, cs = begin(monkeypatch)
  active = []
  for i in range(260):
    ref = step(monkeypatch, c, cs, i, scene(i, side, spread=1.15 if i//5 % 4 == 0 else .82))
    active.append(ref.active)
  assert all(active[60:]) and ref.weight == 1.
  assert ref.offset*(1 if side == 1 else -1) == pytest.approx(.395, abs=.01)
  # A clearly seen closed side still ends it on the same frame.
  ref = step(monkeypatch, c, cs, 260, scene(260, side, edge=1.4, spread=.18))
  assert not ref.active


VETOES = dict(driver=('steeringPressed', True), gas=('gasPressed', True), brake=('brakePressed', True), signal=('leftBlinker', True),
              standstill=('standstill', True), gear=('gearShifter', 'reverse'), fault=('steerFaultTemporary', True))


@pytest.mark.parametrize('paint', ['two', 'one', 'predicted'])
@pytest.mark.parametrize('veto', [*VETOES, 'junction', 'stale', 'skipped', 'feedback', 'off', 'turn', 'lane_change', 'model'])
def test_every_veto_releases_on_the_same_tick(monkeypatch, paint, veto):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  for i in range(201):
    f = i//5
    gone = paint == 'predicted' and f >= 39
    m = road(f, 2, other=.95 if paint == 'two' or f < 30 else .05, near=.05 if gone else .95)
    args = {}
    if i == 200:
      assert c.camry_lane.active
      if veto in VETOES: setattr(cs, *VETOES[veto])
      if veto == 'junction': c.no_junction_until = 0.
      if veto == 'stale': args['stale'] = True
      if veto == 'skipped': m.frameId += 4
      if veto == 'feedback': args['returned'] = 25
      if veto == 'off': args['active'] = False
      if veto == 'turn': m.meta.turnDirection = 'left'
      if veto == 'lane_change': m.meta.laneChangeState = 'laneChangeStarting'
      if veto == 'model': m.action.desiredCurvature = float('nan')
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, **args)
    record(c, i)
  assert not c.camry_lane.active
  assert c.camry_lane.holding == (veto == 'feedback')


@pytest.mark.parametrize('paint', ['two', 'one'])
@pytest.mark.parametrize('bad', [1, 5, 30])
def test_feedback_mismatch_unwinds_and_resumes(monkeypatch, paint, bad):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  asked, on = [], []
  for i in range(320):
    m = road(i//5, 2, other=.95 if paint == 'two' or i < 150 else .05)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, returned=25 if 200 <= i < 200+bad else 0)
    record(c, i)
    asked.append(abs(c.desired_curvature))
    on.append(c.camry_lane.active)
  held = asked[199:200+bad]
  assert not any(on[200:200+bad]) and all(b <= a for a, b in zip(held, held[1:]))
  if bad <= 5:
    assert all(on[200+bad:]) and c.camry_lane.weight == 1. and asked[201+bad] > asked[199+bad]
  else:
    assert asked[225] == 0. and on[-1]


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('rate', [.10, .20, .40, .80])
def test_opening_edge_is_never_followed(monkeypatch, side, rate):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  for i in range(600):
    m = lane(i//5, 0., width=3.4)
    gap = min(1.2, max(0., rate*(i//5-40)*.05))
    m.laneLines[side].y = [y+(gap if side == 2 else -gap) for y in m.laneLines[side].y]
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if i >= 200:
      assert c.camry_lane.lines.side != side
      assert abs(c.camry_lane.offset) < .11
  assert c.camry_lane.active and c.camry_lane.lines.side == 3-side
  assert abs(c.camry_lane.offset) < .01


@pytest.mark.parametrize('sign', [-1., 1.])
def test_full_strength_centering_with_two_lines_at_city_speed(monkeypatch, sign):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 16.
  for i in range(200):
    before = c.desired_curvature
    c.desired_curvature = tick(monkeypatch, c, cs, i, road(i//5, offset=sign*.10))
    record(c, i)
    assert abs(c.desired_curvature-before)*cs.vEgo**2 <= .05001
  assert c.camry_lane.weight == 1. and .08 < sign*c.camry_lane.lane_goal <= c.camry_lane.LIMIT


@pytest.mark.parametrize('sign', [-1., 1.])
def test_model_against_the_lines_in_a_bend_still_wins(monkeypatch, sign):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  for lines, asked in ((.80, 0.), (.95, 0.), (.20, -.50)):
    c, cs = setup_mode('apex')
    cs.vEgo = 20.
    k = c.curvature = c.desired_curvature = sign*lines/400.
    for i in range(160):
      m = lane(i//5, offset=.04, width=3.3, k=k)
      m.action.desiredCurvature = sign*asked/400.
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
      assert not c.camry_lane.active


@pytest.mark.parametrize('side', [-1., 1.])
def test_lines_moving_away_keep_the_correction_despite_a_misread_heading(monkeypatch, side):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  for i in range(240):
    frame = i//5
    m = lane(frame, offset=side*(.10+.0035*frame), slope=-side*.05/cs.vEgo, width=3.1)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
  assert c.camry_lane.active and side*c.desired_curvature*cs.vEgo**2 > .10


def test_speed_changes_keep_apex_at_full_strength(monkeypatch):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  for i in range(960):
    cs.vEgo = 26.-abs(i-560)*.02
    prior = c.desired_curvature
    c.desired_curvature = tick(monkeypatch, c, cs, i, lane(i//5, offset=.10, width=3.45))
    record(c, i)
    assert abs(c.desired_curvature-prior)*cs.vEgo**2 <= .05001
    if i >= 160:
      assert c.camry_lane.active and c.camry_lane.runs == 1 and c.camry_lane.weight == 1.


@pytest.mark.parametrize('side', [-1., 1.])
def test_misread_bend_peaks_lower_and_ends_closer(monkeypatch, side):
  from openpilot.tools import ragepilot_centering_sim as sim
  scene = sim.scene
  strength = lambda t: max(0., min(1., t-2., 11.-t))

  def biased_lines(frame, *args, **kwargs):
    model = scene(frame, *args, **kwargs)
    for line in model.laneLines[1:3]:
      line.y = [y+side*.006*strength(frame*.05)*x for x, y in zip(line.x, line.y)]
    return model

  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  monkeypatch.setattr(sim, 'scene', biased_lines)
  trace = []
  rows = sim.run(controller='apex', speed=20., seconds=16., preferred=-.10, jitter=0., wander=0., mismatch=0.,
                 bend=(lambda t: 0., lambda t: side*.10*strength(t)), trace=trace)
  assert all(row[1] for row in trace if row[0] >= 2.)
  # Without lane memory: 28 cm peak and 11.5 cm at the end.
  assert max(abs(row[0]) for row in rows) < .26
  assert abs(rows[-1][0]) < .10


@pytest.mark.parametrize('moving', [1, 2])
def test_split_with_fading_steady_line(monkeypatch, moving):
  def split(f):
    return road(f, moving, offset=0., width=3.4, out=.005*max(0, f-40),
                near=.10 if 78 <= f < 125 else .95, stds=(.10, .60 if 78 <= f < 125 else .10))

  rows, a = drive(monkeypatch, split, 150, speed=20.)
  assert rows[385][0]
  assert not any(row[0] for row in rows[470:625])
  assert a.active and a.lines.side == 3-moving
  assert max(abs(row[2]) for row in rows[390:] if row[0]) < .03


@pytest.mark.parametrize('side', [-1., 1.])
def test_no_new_authority_from_coast(monkeypatch, side):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  lost = False
  for i in range(360):
    p = .95 if i < 200 else .05
    m = road(i//5, 2, offset=.12*side, other=p, near=p)
    if i >= 245:
      m.action.desiredCurvature = -.20*side/cs.vEgo**2
    goal = tick(monkeypatch, c, cs, i, m)
    limit = .02/cs.vEgo**2
    c.desired_curvature += max(-limit, min(limit, goal-c.desired_curvature))
    record(c, i)
    a = c.camry_lane
    if i == 199:
      assert a.active and a.weight == 1.
    if i >= 200:
      assert a.memory.trust == 0.
      if not a.active:
        lost = True
      assert not (lost and a.active)
  assert lost
