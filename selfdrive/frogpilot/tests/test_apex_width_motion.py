"""Measure fast forks over the opening itself, without a lane-derived velocity correction."""
from math import sin

import pytest
from openpilot.selfdrive.controls.lib.ragepilot_camry import LowSpeedApex
from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import (
  record,
  setup_mode,
  tick,
)
from openpilot.selfdrive.toad_modeld.path_recovery import lane_geometry


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('travel', [-.12, .065, .12])
@pytest.mark.parametrize('symmetric', [False, True])
def test_opening_while_car_is_moving(monkeypatch, side, travel, symmetric):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  lane = c.camry_lane
  sign = 1 if side == 2 else -1
  first = None
  for f in range(49):
    growth = .033*max(0, f-39)
    offset = sign*travel*(20-f)/36
    m = road(f, side, offset=offset, width=3.38+(growth if symmetric else 0.), out=0. if symmetric else growth)
    for line in m.laneLines[1:]+m.roadEdges+[m.position]:
      line.y = [y-sign*travel*x/36. for x, y in zip(line.x, line.y)]
    for i in range(5*f, 5*f+5):
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
      if lane.memory.left_out is not None and first is None:
        first = f
  if symmetric:
    assert first is None and lane.active and not lane.lines.side
  else:
    assert first == 45 and lane.memory.left_out == side-1
    assert lane.active and lane.lines.side == 3-side
    assert abs(lane.offset-offset) < .01


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('case', ['different_width', 'uncertain'])
def test_unrelated_openings_cannot_replace_the_long_comparison(side, case):
  lane = LowSpeedApex(observer=True)
  lane.active, lane.weight, lane.hysteresis = True, 1., None
  sign = 1 if side == 2 else -1
  for f in range(41):
    older = f < 25
    # The last 15 cm occurs after an earlier change of both stripes.
    # The wider pair is either poorly measured or a different width.
    width = 3.4 if older else (3.7 if case == 'different_width' else 3.45)
    extra = .038*max(0, f-34)
    center = sign*(.5 if case == 'different_width' else .18)*extra
    stds = (.06, .06) if case == 'different_width' else (.23, .16)
    m = road(f, side, width=width+extra, offset=center, stds=stds)
    g = lane_geometry(m, 20., confidence_floor=.60)
    lane.frames.append((.05*f, g, 0.))
    assert not lane._split(m, 20., .05*f, g)


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('symmetric', [False, True])
@pytest.mark.parametrize('travel', [-.12, 0., .12])
@pytest.mark.parametrize('curve', [-.12, .12])
def test_car_reversing_lateral_motion_before_an_opening(side, symmetric, travel, curve):
  lane = LowSpeedApex(observer=True)
  lane.active, lane.weight, lane.hysteresis = True, 1., None
  sign = 1 if side == 2 else -1
  for f in range(50):
    # A continuous parabolic lateral path over 1.8 s. Move both
    # stripes with the car, then open one or both independently.
    u = (f-2)/36
    offset = sign*(travel*(.5-u)+4.*curve*u*(1.-u))
    lane.drift = sign*(-travel+4.*curve*(1.-2.*u))/1.8
    growth = .033*max(0, f-34)
    m = road(f, side, offset=offset, width=3.38+(growth if symmetric else 0.), out=0. if symmetric else growth)
    for line in m.laneLines[1:]+[m.position]:
      line.y = [y+x*lane.drift/20. for x, y in zip(line.x, line.y)]
    stamp = 10.+f*.05
    g = lane_geometry(m, 20., confidence_floor=.60)
    assert g.valid
    lane.frames.append((stamp, g, 0.))
    split = lane._split(m, 20., stamp, g)
    if not symmetric and f == 40:
      assert split and lane.opening_side == side-1
      return
    assert not split


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('symmetric', [False, True])
def test_paint_error_does_not_reverse_the_first_decision(side, symmetric):
  lane = LowSpeedApex(observer=True)
  lane.active, lane.weight, lane.hysteresis = True, 1., None
  sign = 1 if side == 2 else -1
  lane.drift = -sign*.05
  for f in range(4, 51):
    offset = sign*.05*(75-f)/20.
    extra = .033*max(0, f-39)
    m = road(f, side, width=3.2+(extra if symmetric else 0.), offset=offset, out=0. if symmetric else extra)
    for j, line in enumerate(m.laneLines[1:3], 1):
      noise = sign*.01*sin(f*(.67 if side == j else .49))
      line.y = [y+noise+x*lane.drift/20. for y, x in zip(line.y, line.x)]
    g = lane_geometry(m, 20., confidence_floor=.60)
    lane.frames.append((9.995+.05*f, g, 0.))
    if lane._split(m, 20., 9.995+.05*f, g):
      assert not symmetric
      assert f == 45 and lane.opening_side == side-1
      return
  assert symmetric
