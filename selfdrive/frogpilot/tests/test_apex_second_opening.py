"""A second fork and the original opening resuming need different width references."""
import pytest
from openpilot.selfdrive.controls.lib.ragepilot_camry import LowSpeedApex
from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory
from openpilot.selfdrive.toad_modeld.path_recovery import lane_geometry


@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('true_wider', [False, True])
def test_width_when_stripe_departs_again(moving, true_wider):
  mem = LaneMemory()
  for f in range(10):
    mem.update(road(f, moving, offset=0.), 20., .05*f, None, 3.2)
  prior = mem.width_at
  mem.follow_steady(moving-1, 3.2)
  for f in range(10, 41):
    mem.update(road(f, moving, width=3.7, offset=0.), 20., .05*f, None, 3.2)
  assert mem.ready and mem.width == pytest.approx(3.7)
  m = road(41, moving, width=3.7, offset=0.)
  sign = 1 if moving == 2 else -1
  line = m.laneLines[moving]
  line.y = [y+sign*.6*min(x/25., 1.) for x, y in zip(line.x, line.y)]
  if not true_wider:
    m.position.y = [y-sign*.25 for y in m.position.y]
  mem.update(m, 20., 2.05, None, 3.2)
  assert mem.left_out == moving-1
  assert mem.width == pytest.approx(3.7 if true_wider else 3.2)
  assert (mem.width_at == prior) != true_wider


@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('extra', [.18, .32, .40])
def test_parallel_exit_during_biased_fallback(moving, extra):
  mem = LaneMemory()
  for f in range(10):
    mem.update(road(f, moving, offset=0.), 20., .05*f, None, 3.2)
  prior = mem.width_at
  mem.follow_steady(moving-1, 3.2)
  mem.forget()
  sign = 1 if moving == 2 else -1
  for f in range(20, 180):
    bias = min(.10, .5*extra)
    travel = bias*min(1., (f-20)/60.)
    m = road(f, moving, offset=-sign*travel, out=extra)
    m.position.y = [-.04+sign*(bias-travel)*min(x/25., 1.) for x in m.position.x]
    mem.update(m, 20., .05*f, None, 3.2)
    assert mem.ambiguous and not mem.ready and mem.width_at == prior


@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('travel', [.09, .096])
def test_new_fork_while_converging_on_wider_midpoint(moving, travel):
  lane = LowSpeedApex(observer=True)
  lane.active, lane.weight, lane.hysteresis = True, 1., None
  mem = lane.memory
  for f in range(10):
    mem.update(road(f, moving, offset=0.), 20., .05*f, None, 3.2)
  mem.follow_steady(moving-1, 3.2)
  for f in range(10, 40):
    mem.update(road(f, moving, width=3.6, offset=0.), 20., .05*f, None, 3.2)
  assert mem.width == pytest.approx(3.6)
  sign = 1 if moving == 2 else -1
  for f in range(40, 81):
    # By the first qualifying opening the car moved 9 to 9.6 cm toward the
    # wider center. Its earlier motion can reverse the apparent side.
    m = road(f, moving, offset=sign*(80-f)*travel/36, width=3.6, out=.033*max(0, f-74))
    stamp = .05*f
    mem.update(m, 20., stamp, None, 3.2)
    g = lane_geometry(m, 20., confidence_floor=.60)
    lane.frames.append((stamp, g, 0.))
    assert bool(lane._split(m, 20., stamp, g)) == (f == 80)
  lane._follow_split(mem, m)
  assert mem.left_out == moving-1 and mem.width == pytest.approx(3.6)
