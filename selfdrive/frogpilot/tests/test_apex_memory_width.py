"""A pause in a split does not prove that the departing line is back."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_memory import drive, road
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory


@pytest.mark.parametrize('speed', [13., 27.])
@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('width', [3.48, 3.80, 3.95, 4.10])
@pytest.mark.parametrize('preview', [False, True])
def test_wide_plateau_then_exit(monkeypatch, speed, moving, width, preview):
  def scene(f):
    m = road(f, moving, offset=0.)
    line = m.laneLines[moving]
    sign = 1 if moving == 2 else -1

    def growth(x):
      frame = f + (20*x/speed if preview else 0.)
      return min(width-3.2, .02*max(0., frame-40)) + .02*max(0., frame-145)

    line.y = [y+sign*growth(x) for x, y in zip(line.x, line.y)]
    return m

  rows, a = drive(monkeypatch, scene, 190, speed=speed)
  assert rows[100][0]
  # Neither static parallel paint nor a continuing departure justifies
  # adopting the branch. Check every tick, including duplicate frames.
  start = 0 if preview else 85*5
  assert all(not r[0] or abs(r[2]) < .01 for r in rows[start:])
  assert all(not r[0] for r in rows[110*5:])
  assert any(r[3] == 'ambiguous_width' for r in rows[85*5:110*5])
  assert not a.holding


def observe(memory, frame, width, *, center=False, faded=False, spread=0.):
  out = width-3.2
  m = road(frame, 2, offset=-out/2 if center else 0., out=out, other=.05 if faded else .95)
  if spread:
    line = m.laneLines[2]
    line.y = [y+spread*x/25. for x, y in zip(line.x, line.y)]
  if center:
    m.position.y = [-.04]*len(m.position.x)
  memory.update(m, 20., frame*.05, None, 3.2)


def split():
  memory = LaneMemory()
  for i in range(10):
    observe(memory, i, 3.2)
  memory.follow_steady(1, 3.2)
  return memory


@pytest.mark.parametrize('width', [3.89, 3.90, 3.91, 3.95, 4., 4.01, 4.10])
def test_wide_return_requires_distinct_paired_frames(width):
  memory = split()
  for i in range(10, 29):
    for _ in range(5):
      observe(memory, i, width)
    assert memory.ready and memory.side == 1
  observe(memory, 29, width)
  assert memory.reason == 'ambiguous_width' and not memory.ready
  # A brief dip, repeated crossing or a gap in trustworthy paint must
  # not permit either a one-line restart or a false pair.
  for i, w in enumerate([3.2, 3.2, width, 3.2, 3.2, 3.2, width, 3.28, 3.26, 3.28], 30):
    observe(memory, i, w, faded=i == 35)
    assert memory.left_out == 1 and not memory.ready
  for i in range(40, 47):
    observe(memory, i, 3.2)
  assert memory.ready and memory.left_out is None and memory.side == 0


def test_new_center_requires_alignment_and_parallel_paint():
  memory = split()
  for i in range(10, 30):
    observe(memory, i, 3.95)
  assert not memory.ready
  for i in range(30, 60):
    observe(memory, i, 3.95, center=True, spread=.20 if i == 45 else 0.)
    assert not memory.ready
  for i in range(60, 72):
    observe(memory, i, 3.95, center=True)
  assert memory.ready and memory.side == 0 and memory.width == pytest.approx(3.95)


def test_wide_choice_gap_cannot_prove_the_exit_returned():
  memory = split()
  for i in range(10, 30):
    observe(memory, i, 4.10)
  assert memory.reason == 'ambiguous_width'
  # At 4.10 m the wide-lane prompt excludes Apex for several seconds.
  # When it expires there is no fresh evidence of a valid lane yet.
  for i in range(171, 211):
    observe(memory, i, 4.10)
    assert not memory.ready and memory.side == 0
  for i in range(211, 218):
    observe(memory, i, 3.20)
  assert memory.ready and memory.side == 0


def test_an_ordinary_pair_can_recover_despite_a_width_spike():
  memory = split()
  memory.follow_steady(1, 3.37)
  for i in range(10, 30):
    observe(memory, i, 3.61 if 12 <= i <= 14 else 3.55)
  assert memory.ready and memory.left_out is None and memory.side == 0


def test_short_width_dip_ages_out_without_a_false_return():
  memory = split()
  for i in range(10, 30):
    observe(memory, i, 3.2 if i == 18 else 3.95)
  assert memory.ready and memory.side == 1
  for i in range(30, 38):
    observe(memory, i, 3.95)
    assert memory.ready and memory.side == 1
  observe(memory, 38, 3.95)
  assert not memory.ready and memory.reason == 'ambiguous_width'


@pytest.mark.parametrize('speed', [13., 27.])
def test_parallel_jitter_does_not_drop_a_marking(monkeypatch, speed):
  def parallel(f):
    width = 3.2 + (.04 if (f//3)%2 else -.04)
    return road(f, offset=.02 if f%2 else -.02, width=width)

  rows, a = drive(monkeypatch, parallel, 75, speed=speed)
  assert all(r[0] and abs(r[2]) <= .021 for r in rows[100:])
  assert a.memory.left_out is None and not a.lines.side


@pytest.mark.parametrize("moving", [1, 2])
@pytest.mark.parametrize("follows_pair", [False, True])
def test_small_opening_uses_the_path_as_well_as_the_near_line(moving, follows_pair):
  memory = split()
  memory.follow_steady(moving-1, 3.2)
  for i in range(10, 30):
    m = road(i, moving, offset=0., out=.18)
    if follows_pair:
      sign = 1 if moving == 2 else -1
      m.position.y = [-.04 + sign*.09*min(1., x/25.) for x in m.position.x]
    memory.update(m, 20., i*.05, None, 3.2)
  if follows_pair:
    assert memory.ready and memory.side == 0 and memory.left_out is None
  else:
    assert not memory.ready and memory.reason == 'ambiguous_width'
