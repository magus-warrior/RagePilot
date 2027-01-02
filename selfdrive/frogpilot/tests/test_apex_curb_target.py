"""One stripe and a remembered width. Edge uncertainty may restrict a correction."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_clearance import scene
from openpilot.selfdrive.frogpilot.tests.test_apex_lines import step
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import setup_mode
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory
from openpilot.selfdrive.toad_modeld.single_line_clearance import EDGE_RESERVE_M, EDGE_STD_MULTIPLIER, HALF_BODY_M


def view(frame, side, distance, room, *, sigma=.33, weak=.10):
  edge = room + HALF_BODY_M + EDGE_RESERVE_M + EDGE_STD_MULTIPLIER*sigma - distance
  return scene(5*frame, side, distance=distance, edge=edge, spread=sigma, weak=weak, width=3.1)


def measure(memory, frame, side, distance, room, **kwargs):
  m = view(frame, side, distance, room, **kwargs)
  return memory._measure(m, 19., 10.+.05*frame, None, 3.1)


def known_lane():
  memory = LaneMemory()
  memory.width, memory.width_at, memory.width_frames = 3.1, 10., 20
  return memory


@pytest.mark.parametrize('side', [1, 2])
def test_curb_uncertainty_cannot_pull_toward_a_close_stripe(side):
  # Frames 42492-42494, mirrored. Right stripe is already closer than the remembered half-width.
  mem = known_lane()
  for i, (distance, room) in enumerate(((1.447, 1.198), (1.434, 1.173), (1.433, 1.198))):
    g, _ = measure(mem, i, side, distance, room)
    assert g.condition == 'single'
    assert g.lane_offset == pytest.approx(0., abs=1e-8)
    assert mem.width == 3.1 and mem.width_at == 10.
  assert measure(mem, 3, side, 1.451, 1.106) is None
  assert mem.reason == 'no_room'


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('distance, room, expected', [
  (1.55, 1.21, 0.), (1.45, 1.35, 0.), (1.30, 1.40, .10),
  (1.30, 1.65, .25), (1.66, 1.48, -.11), (1.66, 1.80, -.11),
])
def test_room_only_limits_supported_movement(side, distance, room, expected):
  g, _ = measure(known_lane(), 0, side, distance, room)
  assert g.lane_offset == pytest.approx((1 if side == 1 else -1)*expected, abs=1e-8)


@pytest.mark.parametrize('side', [1, 2])
def test_clearance_gate_stays_immediate_on_both_sides(side):
  mem = known_lane()
  for i, delta in enumerate((.015, -.001, .001, -.015, .015)):
    match = measure(mem, i, side, 1.46, HALF_BODY_M+.20+delta)
    if delta < 0:
      assert match is None and mem.reason == 'no_room'
    else:
      assert match is not None


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('sigma', [0., .02])
def test_measured_curb_can_still_require_motion_away(side, sigma):
  # After allowing for the body and reserve, only 1.31 m physically fits.
  room = 1.31 - EDGE_STD_MULTIPLIER*sigma
  g, _ = measure(known_lane(), 0, side, 1.45, room, sigma=sigma)
  assert g.lane_offset == pytest.approx((1 if side == 2 else -1)*.14)


@pytest.mark.parametrize('side', [1, 2])
def test_stripe_precision_and_clearance_are_independent(side):
  floor = HALF_BODY_M+.20
  mem = known_lane()
  for i, (std, margin, fraction) in enumerate(((.10, .31, 1.), (.10, .15, .5), (0., .01, 1.))):
    m = view(i, side, 1.45, floor+margin)
    m.laneLineStds[side] = std
    g, _ = mem._measure(m, 19., 10.+i*.05, None, 3.1)
    assert g.confidence == pytest.approx(.95*fraction)
    assert g.lane_offset == pytest.approx(0., abs=1e-8)


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('margins, supported', [
  ((.025,)*5, True),
  ((.015, .025, .030, .09, .14), True),
  ((.12, .06, .11, .01, .03), False),
])
def test_initial_clearance_uses_the_same_five_camera_frames(side, margins, supported):
  mem = known_lane()
  floor = HALF_BODY_M+.20
  for i, margin in enumerate(margins):
    m = view(i, side, 1.46, floor+margin)
    for _ in range(5):
      mem.update(m, 19., 10.+.05*i, None, 3.1)
      assert mem.ready == (i == 4 and supported)
  # A real loss of clearance must break even a previously stable track.
  mem.update(view(5, side, 1.46, floor-.001), 19., 10.25, (0., 0.), 3.1)
  assert not mem.ready and not mem.recent and mem.reason == 'no_room'
  for i in range(6, 11):
    mem.update(view(i, side, 1.46, floor+.08), 19., 10.+.05*i, None, 3.1)
    assert mem.ready == (i == 10)


@pytest.mark.parametrize('side', [1, 2])
def test_uncertain_curb_does_not_create_a_steer_step(monkeypatch, side):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 19.
  c.camry_lane.memory = known_lane()
  c.camry_lane.memory.width_at = 9.99
  for i in range(120):
    m = view(i//5, side, 1.44, 1.26)
    ref = step(monkeypatch, c, cs, i, m)
  assert ref.active and ref.lines.side == side
  assert ref.offset == pytest.approx(0., abs=1e-8)
  assert ref.lane_goal == pytest.approx(0., abs=1e-8)
  assert c.desired_curvature == pytest.approx(0., abs=1e-8)


@pytest.mark.parametrize('side', [1, 2])
def test_established_track_does_not_exit_on_a_smaller_positive_margin(side):
  mem = known_lane()
  for i, margin in enumerate([.18]*5 + [.01, .14, .025, .18, .012]):
    mem.update(view(i, side, 1.46, HALF_BODY_M+.20+margin), 19., 10.+.05*i, (0., 0.) if i >= 5 else None, 3.1)
    assert mem.ready == (i >= 4)
  mem.update(view(10, side, 1.46, HALF_BODY_M+.199), 19., 10.5, (0., 0.), 3.1)
  assert not mem.ready and mem.reason == 'no_room'


@pytest.mark.parametrize('side', [1, 2])
def test_raw_off_lane_check_precedes_any_position_constraint(side):
  mem = known_lane()
  assert measure(mem, 0, side, 1.84, 1.15) is None
  assert mem.reason == 'off_lane'


@pytest.mark.parametrize('side', [1, 2])
def test_duplicate_and_missing_frames_cannot_establish_a_new_track(side):
  mem = known_lane()
  for i in (0, 1, 2, 3, 3, 9, 10, 11, 12, 13):
    mem.update(view(i, side, 1.46, 1.29), 19., 10.+.05*i, None, 3.1)
    assert mem.ready == (i == 13)
