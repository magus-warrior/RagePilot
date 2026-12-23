from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery, SteadyCentering
from openpilot.selfdrive.toad_modeld.single_line_clearance import LaneWidth, TYPICAL_WIDTH_M, clear_junction_until, measure_boundary


def scene(sign=1, distance=1.30, width=TYPICAL_WIDTH_M):
  def line(y):
    return NS(x=[0., 5., 10., 15., 20., 30.], y=[y] * 6)
  left, right = (distance, width-distance) if sign > 0 else (width-distance, distance)
  return NS(laneLines=[None, line(-left-.04), line(right-.04)], laneLineProbs=[0., .96, .1] if sign > 0 else [0., .1, .96],
            laneLineStds=[.2, .15, .15], roadEdges=[line(-3.), line(3.)], roadEdgeStds=[.2, .2],
            frameId=0, position=line(0.), meta=NS(laneChangeState='off', turnDirection='none'))


def step(r, m, i, **changes):
  m.frameId = i//5
  args = dict(now=10.01+i*.01, model_time=10.+m.frameId*.05, model_valid=True, speed=14., curvature=0.,
              enabled=True, conditional=True, clearance_allowed=True, active=True, blinker=False, override=False)
  return r.update(m, **{**args, **changes})


@pytest.mark.parametrize('speed', [5., 10., 18., 30., 35.])
def test_mirrored_clearance_does_not_pull_towards_paint(speed):
  results = []
  for sign in [-1, 1]:
    r, m = ModelPathRecovery(), scene(sign)
    a = [step(r, m, i, speed=speed) for i in range(410)]
    assert a[:100] == [0.]*100
    assert sign*a[-1] > 0.
    assert all(0 <= sign*v <= min(.0015, .06/speed**2) for v in a)
    assert all(abs(y-x) <= .01*min(.0003, .045/speed**2)+1e-12 for x,y in zip(a,a[1:]))
    assert r.status['centering_condition'] == ('left_line' if sign == 1 else 'right_line')
    assert r.status['path_recovery_lane_offset_m'] is None
    assert r.status['visible_line_target_m'] == pytest.approx(TYPICAL_WIDTH_M/2.)
    results.append(a)
    r, m = ModelPathRecovery(), scene(sign, distance=1.60, width=3.5)
    assert not any(step(r, m, i, speed=speed) for i in range(220))
  assert results[0] == pytest.approx([-x for x in results[1]])


@pytest.mark.parametrize('sign', [-1,1])
@pytest.mark.parametrize('cause', ['no_line','std','driver','brake','gap','restricted','invalid','blindspot_or_split','side',
                                   'crossing','turn','bad_edge','narrow','jump','weak','stale','signal','two_lines','speed','curve'])
def test_cancels_clearance_and_requires_fresh_evidence(sign, cause):
  r, m = ModelPathRecovery(), scene(sign)
  for i in range(200):
    trim = step(r, m, i)
  assert trim*sign > 0
  side = 1 if sign > 0 else 2
  args = {}
  if cause == 'no_line': m.laneLineProbs[side] = .1
  if cause == 'std': m.laneLineStds[side] = .36
  if cause == 'driver': args['override'] = True
  if cause == 'brake': args['active'] = False
  if cause == 'gap': args['model_time'] = 11.8
  if cause == 'restricted': args.update(limited=True, matched_output=True)
  if cause == 'invalid': args.update(model_valid=False)
  if cause == 'blindspot_or_split': args.update(clearance_allowed=False)
  if cause == 'side': m = scene(-sign)
  if cause == 'crossing': m.meta.laneChangeState = 'laneChangeStarting'
  if cause == 'turn': m.meta.turnDirection = 'left'
  if cause == 'bad_edge': m.roadEdgeStds[2-side] = .6
  if cause == 'narrow': m.roadEdges[2-side].y = [sign*1.25]*6
  if cause == 'jump': m = scene(sign, distance=1.12)
  if cause == 'weak': m.laneLineProbs[side] = .88
  if cause == 'stale': args['now'] = 12.3
  if cause == 'signal': args['blinker'] = True
  if cause == 'two_lines': m.laneLineProbs[3-side] = .98
  if cause == 'speed': args['speed'] = 4.
  if cause == 'curve': args['curvature'] = -.003
  value = step(r,m,200,**args) - args.get('curvature',0.)
  if cause == 'two_lines':
    # Two markings hand over to ordinary centering, which starts from nothing.
    assert 0. < sign*value*14**2 <= SteadyCentering.RATE*.01 + 1e-9
    assert r.status['centering_condition'] == 'consistent'
  else:
    assert value == 0. and not r.status['path_recovery_active']
  assert not any(step(r,scene(sign),i) for i in range(205,285))


@pytest.mark.parametrize('width', [2.8, 3.09, 3.45])
def test_learned_width_and_half_width_reference(width):
  w = LaneWidth()
  for i in range(20):
    w.update(1.+i*.05,width)
  assert w.update(2.) == pytest.approx(width)
  for side in [-1,1]:
    assert measure_boundary(scene(side, width/2, width), 10., .04, width).error == pytest.approx(0.)
    assert measure_boundary(scene(side, width/2-.1, width), 10., .04, width).error == pytest.approx(.1)
  assert w.update(3.) == TYPICAL_WIDTH_M


def test_clearance_junction_veto_expires():
  raw = b'{"onroad":true,"junction_inputs_valid":true,"junction":null,"published_at_unix":20}'
  assert clear_junction_until(raw, 20.5, 45.) == 46.
  for other in (None, b'{}', b'?', raw.replace(b'null', b'{"kind":"fork"}'), raw.replace(b'true', b'false', 1),
                raw.replace(b'valid":true', b'valid":false'), raw.replace(b'junction_inputs_valid', b'old_field')):
    assert clear_junction_until(other,20.5,45.) == 0.
  assert clear_junction_until(raw,22.,45.) == 0.
  assert clear_junction_until(raw,19.,45.) == 0.


@pytest.mark.parametrize('sign', [-1, 1])
def test_uncertain_distant_edge_and_tick_counts(sign):
  r, m = ModelPathRecovery(), scene(sign, distance=1.25, width=3.35)
  other = int(sign > 0)
  m.roadEdges[other].y = [sign * 5.25 - .04] * 6
  m.roadEdgeStds[other] = .82
  values = [step(r, m, i) for i in range(170)]
  assert values[:100] == [0.] * 100
  assert 0. < values[-1]*sign*14**2 <= .06
  assert r.status['one_line_request_ticks'] == sum(t != 0. for t in values)
  assert r.status['two_line_request_ticks'] == 0
  prior = r.status['one_line_request_ticks']
  m.roadEdges[other].y[2] = sign * 3.5 - .04
  assert step(r, m, 170) == 0.
  assert r.status['visible_line_check'] == 'edge_margin'
  assert r.status['one_line_request_ticks'] == prior
  m.roadEdges[other].y[2] = sign * 5.25 - .04
  assert not any(step(r, m, i) for i in range(171, 270))


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('std', [float('nan'), float('inf'), -.01, 1.6])
def test_unusable_edge_cannot_be_rescued_by_distance(sign, std):
  m = scene(sign)
  other = int(sign > 0)
  m.roadEdges[other].y = [sign * 20.] * 6
  m.roadEdgeStds[other] = std
  assert measure_boundary(m, 14., .04) is None


@pytest.mark.parametrize('sign', [-1, 1])
def test_margin_reserves_displacement_and_rejects_branch(sign):
  m = scene(sign, distance=1.25, width=3.35)
  other = int(sign > 0)
  m.roadEdgeStds[other] = .50
  m.roadEdges[other].y = [sign*3.50 - .04]*6
  assert measure_boundary(m, 14., .04) is None
  m.roadEdges[other].y = [sign*4.50 - .04]*6
  assert measure_boundary(m, 14., .04) is not None
  m.laneLines[1+other].y[2] += sign*.5
  assert measure_boundary(m, 14., .04) is None


@pytest.mark.parametrize('sign', [-1, 1])
def test_widening_episode_is_a_veto_and_never_trains_width(sign):
  r = ModelPathRecovery()
  m = scene(sign, distance=1.30, width=3.30)
  m.laneLineProbs[1:3] = [.97, .97]
  for i in range(120):
    step(r, m, i)
  assert r.lane_width.width == pytest.approx(3.30)
  m = scene(sign, distance=1.30, width=3.30)
  for i in range(120, 250):
    last = step(r, m, i)
  assert sign*last > 0.
  # Rounded spans from the low-confidence widening, mirrored on both sides.
  for k, span in enumerate([3.98, 4.18, 4.44, 5.22, 5.96, 5.25, 4.57, 4.01]):
    m = scene(sign, distance=1.30, width=span)
    if span > 4.2:
      m.laneLineProbs[1:3] = [.50, .84]
    for i in range(250 + k*10, 260 + k*10):
      assert step(r, m, i) == 0.
      assert r.status['centering_condition'] == 'changing_width'
      assert r.lane_width.width == pytest.approx(3.30)
  m = scene(sign, distance=1.30, width=3.30)
  assert not any(step(r, m, i) for i in range(330, 430))
  assert any(sign*step(r, m, i) > 0. for i in range(430, 436))
