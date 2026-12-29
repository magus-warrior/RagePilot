"""A disputed width must end when the lane is back, and only then."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory


def observe(memory, frame, moving, out, *, follows=0.):
  """follows: how far the car and path moved from the old half-width toward the pair."""
  sign = 1 if moving == 2 else -1
  m = road(frame, moving, offset=0., out=out)
  for line in m.laneLines[1:3]:
    line.y = [y-sign*follows for y in line.y]
  memory.update(m, 20., frame*.05, None, 3.2)


def dispute(moving):
  memory = LaneMemory()
  for i in range(10):
    observe(memory, i, moving, 0.)
  memory.follow_steady(moving-1, 3.2)
  for i in range(10, 32):
    observe(memory, i, moving, .28)
  assert memory.reason == 'ambiguous_width' and not memory.ready
  return memory


@pytest.mark.parametrize('moving', [1, 2])
def test_lane_back_near_its_width_ends_the_dispute(moving):
  # Drive p0b58d0_, 505 to 513 s: both lines strong, the width settled
  # about 9 cm over the remembered one with ordinary jitter.
  memory = dispute(moving)
  for i in range(32, 60):
    observe(memory, i, moving, .09+(.025 if i % 2 else -.015))
  assert memory.ready and memory.side == 0 and memory.left_out is None


@pytest.mark.parametrize('moving', [1, 2])
def test_slightly_wider_pair_needs_the_path_to_leave_the_old_half(moving):
  memory = dispute(moving)
  for i in range(32, 90):
    observe(memory, i, moving, .18)
    assert not memory.ready
  for i in range(90, 120):
    observe(memory, i, moving, .18, follows=.09)
  assert memory.ready and memory.side == 0


@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('out', [.24, .28, .60, .75])
@pytest.mark.parametrize('follows', [0., .06])
def test_paused_exit_stays_refused(moving, out, follows):
  memory = dispute(moving)
  for i in range(32, 110):
    observe(memory, i, moving, out, follows=follows)
    assert not memory.ready and memory.reason == 'ambiguous_width'
