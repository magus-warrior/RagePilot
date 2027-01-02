"""Re-establish a changed lane from repeated geometry, retaining the independently measured width."""
import pytest
from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory


def disputed(moving):
  mem = LaneMemory()
  for f in range(10):
    mem.update(road(f, moving, offset=0.), 20., .05*f, None, 3.2)
  mem.follow_steady(moving-1, 3.2)
  for f in range(10, 32):
    mem.update(road(f, moving, offset=0., out=.5), 20., .05*f, None, 3.2)
  assert mem.ambiguous and not mem.ready
  return mem


@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('gap', [False, True])
@pytest.mark.parametrize('offset', [0., .08, .30])
def test_credible_widening_earns_a_new_measurement(moving, gap, offset):
  mem = disputed(moving)
  if gap:
    mem.forget()
  for f in range(40 if gap else 32, 64 if gap else 56):
    m = road(f, moving, width=3.7, offset=offset*(1 if moving == 2 else -1))
    mem.update(m, 20., .05*f, None, 3.2)
  assert mem.ready and not mem.side and not mem.ambiguous
  assert mem.width == pytest.approx(3.7)


@pytest.mark.parametrize('moving', [1, 2])
def test_missing_or_opposite_path_never_endorses_wider_lane(moving):
  mem = disputed(moving)
  for f in range(32, 100):
    m = road(f, moving, out=.18, offset=0.)
    if f < 65:
      del m.position
    else:
      m.position.y = [y+(.08 if moving == 1 else -.08)*min(x/25., 1.) for x,y in zip(m.position.x, m.position.y)]
    mem.update(m, 20., f*.05, None, 3.2)
    assert mem.ambiguous and not mem.ready and mem.width == pytest.approx(3.2)


@pytest.mark.parametrize('moving', [1, 2])
def test_width_recognition_needs_independent_views(moving):
  mem = disputed(moving)
  mem.forget()
  for f in range(40, 79):
    m = road(f, moving, width=3.7, offset=0.)
    if f == 59:
      m.laneLineProbs[moving] = .04
    for _ in range(5):
      mem.update(m, 20., .05*f, None, 3.2)
    assert mem.ambiguous and not mem.ready
  for f in range(79, 84):
    mem.update(road(f, moving, width=3.7, offset=0.), 20., .05*f, None, 3.2)
  assert mem.ready and not mem.side


@pytest.mark.parametrize('moving', [1, 2])
def test_same_departure_restores_previous_width_and_time(moving):
  mem = disputed(moving)
  stamp = mem.width_at
  for f in range(32, 70):
    mem.update(road(f, moving, width=3.7, offset=0.), 20., .05*f, None, 3.2)
  assert mem.ready and mem.width == pytest.approx(3.7)
  mem.follow_steady(moving-1, 3.7)
  assert mem.width == pytest.approx(3.2) and mem.width_at == stamp


@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('offset', [.08, -.08])
def test_preview_from_vehicle_after_touch(moving, offset):
  mem = disputed(moving)
  mem.forget()
  for f in range(40, 64):
    m = road(f, moving, width=3.7, offset=offset)
    u = [min(1., x/25.) for x in m.position.x]
    m.position.y = [-.04+offset*t*t*(3.-2.*t) for t in u]
    mem.update(m, 20., .05*f, None, 3.2)
  assert mem.width == pytest.approx(3.7) and mem.ready


@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('case', ['settled', 'appeared', 'uncertain', 'ordinary', 'outward', 'predicted'])
def test_damping_during_a_large_return(moving, case):
  from openpilot.selfdrive.controls.lib.ragepilot_camry import LowSpeedApex

  lane = LowSpeedApex(observer=True)
  sign = 1 if moving == 2 else -1
  lane.speed, lane.observer_share, lane.tick_now, lane.prior = 20., 1., 2., 0.
  lane.offset, lane.drift = sign*.04, -sign*.10
  lane.memory.pair = 3.6, lane.offset
  lane.memory.width = 3.6
  lane.memory.prior_lane = moving-1, 2.8, .0
  start = sign*(.08 if case == 'appeared' else .36)
  for f in range(41):
    lane.widths.append((.05*f, 3.6, start+(lane.offset-start)*f/40))
  if case == 'uncertain':
    lane.memory.pair = None
  elif case == 'ordinary':
    lane.memory.prior_lane = None
  elif case == 'outward':
    lane.drift *= -1.
  elif case == 'predicted':
    lane.drift *= .5
  predicted = lane.drift*.75 if case != 'predicted' else lane.drift*1.5
  lane.observer.predict = lambda *_: (0., predicted, 0.)
  goal = lane._goal(0.)
  if case == 'settled':
    assert goal == pytest.approx(lane.drift*lane.CENTER_GAIN[1])
  else:
    lane.memory.prior_lane = None
    assert goal == pytest.approx(lane._goal(0.))


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('offset', [0., .08])
def test_fresh_paired_history_on_a_centered_return(side, offset):
  mem = LaneMemory()
  for f in range(10):
    mem.update(road(f, side, offset=0., width=2.8), 27., .05*f, None, 3.2)
  mem.follow_steady(side-1, 2.8)
  for f in range(10, 30):
    m = road(f, side, width=3.6, offset=offset)
    mem.update(m, 27., .05*f, (offset+(.4 if side == 1 else -.4), 0.), 3.2)
  assert mem.left_out is None and mem.width == pytest.approx(3.6)
  if offset:
    assert not mem.ready
  else:
    assert mem.ready and len(mem.recent) == 8
    for i, (stamp, view, _) in enumerate(mem.recent, start=22):
      assert stamp == pytest.approx(.05*i)
      assert view.lane_offset == pytest.approx(0., abs=1e-6)
      assert view.lane_width == pytest.approx(3.6)


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('supports', [True, False])
def test_slower_return_needs_the_path_to_reach_the_new_center(side, supports):
  mem = LaneMemory()
  for f in range(10):
    mem.update(road(f, side, offset=0., width=2.8), 13., .05*f, None, 3.2)
  mem.follow_steady(side-1, 2.8)
  offset = .32 if side == 2 else -.32
  for f in range(10, 35):
    m = road(f, side, width=3.6, offset=offset)
    dest = offset if supports else 0.
    m.position.y = [-.04+dest*min(1., x/25.) for x in m.position.x]
    mem.update(m, 13., .05*f, None, 3.2)
    if f == 12:
      assert (mem.position_support < 1.) == supports
  assert mem.ready == supports
  assert mem.width == pytest.approx(3.6 if supports else 2.8)


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('case', ['departing', 'returning', 'stationary', 'opposite', 'different_width', 'small_shift'])
def test_outward_motion_after_a_center_change(side, case):
  from openpilot.selfdrive.controls.lib.ragepilot_camry import LowSpeedApex

  lane = LowSpeedApex(observer=True)
  sign = 1. if side == 1 else -1.
  lane.speed, lane.observer_share, lane.tick_now, lane.prior = 20., 1., 2., 0.
  lane.offset, lane.drift = sign*.035, sign*.02
  if case == 'returning':
    lane.drift *= -1.
  projected = -lane.offset if case == 'opposite' else lane.offset
  lane.observer.predict = lambda *_: (projected, lane.drift, 0.)
  lane.memory.pair = 3.6, lane.offset
  lane.memory.width = 3.6
  lane.memory.prior_lane = side-1, 3.45 if case == 'small_shift' else 2.8, .0
  for f in range(41):
    offset = lane.offset if case == 'stationary' else sign*(f-5)*.001
    width = 3.4 if f < 5 and case == 'different_width' else 3.6
    lane.widths.append((.05*f, width, offset))
  goal = lane._goal(0.)
  lane.memory.prior_lane = None
  ordinary = lane._goal(0.)
  if case == 'departing':
    assert goal == pytest.approx(projected*lane.CENTER_GAIN[0]+lane.drift*lane.CENTER_GAIN[1])
    assert abs(goal) > abs(ordinary)
  else:
    assert goal == pytest.approx(ordinary)
