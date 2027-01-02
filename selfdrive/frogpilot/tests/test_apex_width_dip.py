"""A short dip in the measured width must not become a split when it leaves the two-second window."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.ragepilot_camry import LowSpeedApex
from openpilot.selfdrive.toad_modeld.path_recovery import LaneGeometry

XS = [.5*i for i in range(81)]


def first_split(side, width, frames=220, skip=()):
  """width(frame) gives the lane width. Only the marking on `side` moves."""
  apex, sign = LowSpeedApex(observer=True), 1 if side else -1
  for f in range(frames):
    if f in skip:
      continue
    w = width(f)
    center = sign*.5*(w-3.27)
    ys = (center-.5*w, center+.5*w)
    model = NS(laneLines=[None, *(NS(x=XS, y=[y]*81) for y in ys)], laneLineProbs=[0., .80, .80], laneLineStds=[0., .10, .10])
    g = LaneGeometry(valid=True, lane_offset=center, lane_width=w, confidence=.8, max_line_std=.10, min_width_m=w, max_width_m=w)
    if apex._split(model, 20., 10.+.05*f, g):
      apex._follow_split(apex.memory, model)
      return f, apex.memory.left_out, apex.memory.width, apex.memory.width_at
  return None


@pytest.mark.parametrize('side', [0, 1])
@pytest.mark.parametrize('length', [4, 5, 8, 12])
@pytest.mark.parametrize('skip', [(), (57, 58, 59), (64,)])
def test_dip_ages_out(side, length, skip):
  assert first_split(side, lambda f: 3. if 60 <= f < 60+length else 3.27, skip=skip) is None


@pytest.mark.parametrize('side', [0, 1])
def test_repeated_dips(side):
  assert first_split(side, lambda f: 3. if 60 <= f < 65 or 94 <= f < 99 else 3.27) is None


@pytest.mark.parametrize('side', [0, 1])
@pytest.mark.parametrize('rate', [.0052, .012, .033])
@pytest.mark.parametrize('gap', [-4, -2, 0, 8, 30])
def test_fork_after_a_dip_is_as_prompt_as_a_clean_fork(side, rate, gap):
  start = 65+gap

  def fork(f):
    return rate*max(0, f-start)

  clean = first_split(side, lambda f: 3.27+fork(f))
  dipped = first_split(side, lambda f: (3. if 60 <= f < 65 else 3.27)+fork(f))
  assert clean is not None and dipped is not None
  assert dipped[0] <= clean[0] and dipped[1] == clean[1] == side
  assert dipped[2] >= 3.2, 'the dip must not be stored as the lane width'


@pytest.mark.parametrize('side', [0, 1])
@pytest.mark.parametrize('rate', [.0052, .033])
@pytest.mark.parametrize('settled', [30, 80, 120])
def test_fork_from_a_settled_narrow_lane(side, rate, settled):
  start = 60+settled
  hit = first_split(side, lambda f: 3.27 if f < 60 else 3.+rate*max(0, f-start), frames=start+60)
  assert hit is not None and hit[1] == side and hit[2] == pytest.approx(3., abs=.02)
  assert hit[0]-start <= .12/rate+4


@pytest.mark.parametrize('side', [0, 1])
@pytest.mark.parametrize('length', [5, 12])
def test_growing_fork_keeps_its_first_decision_and_original_lane(side, length):
  # A real opening starts eight frames after a brief narrowing. The old
  # detector saw it on frame 97 but stored the narrow five-frame median.
  def width(f):
    if 60 <= f < 60+length:
      return 3.
    return 3.27+.0052*max(0, f-60-length-7)

  hit = first_split(side, width)
  assert hit is not None
  assert hit[:3] == (97, side, 3.27)
  assert hit[3] == pytest.approx(10.+.05*57)  # stamp of the median before the dip


@pytest.mark.parametrize('side', [0, 1])
@pytest.mark.parametrize('depth', [.119, .121, .27])
def test_repeated_crossings_of_opening_threshold(side, depth):
  assert first_split(side, lambda f: 3.27-(depth if f >= 60 and (f-60)%15 < 6 else 0.)) is None


@pytest.mark.parametrize('side', [0, 1])
def test_small_dip_alone_could_not_explain_the_opening(side):
  hit = first_split(side, lambda f: 3.27-(.08 if 60 <= f < 65 else 0.)+.006*max(0, f-87))
  assert hit is not None
  assert hit[:2] == (97, side)
  assert hit[2] == pytest.approx(3.19)


@pytest.mark.parametrize('side', [1, 2])
def test_no_single_stripe_when_the_dip_ages_out(monkeypatch, side):
  from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
  from openpilot.selfdrive.frogpilot.tests.test_steering_modes import record, setup_mode, tick

  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  lane = c.camry_lane
  for frame in range(130):
    model = road(frame, side, width=3.27, offset=0., out=-.27 if 60 <= frame < 65 else 0.)
    for i in range(5*frame, 5*frame+5):
      c.desired_curvature = tick(monkeypatch, c, cs, i, model)
      record(c, i)
      if frame >= 60:
        assert lane.active and lane.weight == 1.
        assert lane.memory.left_out is None and lane.lines.side == 0
        assert lane.memory.width >= 3.20
