"""A returning width can be settled before the brief narrowing reaches the start of the split window."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import record, setup_mode, tick


@pytest.mark.parametrize("moving", [1, 2])
@pytest.mark.parametrize("duration", [16, 17, 18])
def test_flat_return_never_selects_a_departing_line(monkeypatch, moving, duration):
  monkeypatch.setenv("RAGEPILOT_APEX_OBSERVER", "uni")
  c, cs = setup_mode("apex")
  cs.vEgo = 28.2
  a = c.camry_lane
  sign = 1 if moving == 2 else -1
  for f in range(132):
    width = 2.976 if 60 <= f < 60 + duration else 3.120
    m = road(f, moving, width=width, offset=sign*(width-2.976)/2, near=.99, other=.99)
    m.position.y = [-.04*min(1., x/12.5) for x in m.position.x]
    for i in range(5*f, 5*f+5):
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
      if f >= 60:
        assert a.active and a.weight == 1. and a.runs == 1
        assert a.memory.left_out is None and a.lines.side == 0, f


@pytest.mark.parametrize("moving", [1, 2])
@pytest.mark.parametrize("growth", [.0052, .012, .033])
def test_new_growth_as_dip_leaves_window(monkeypatch, moving, growth):
  monkeypatch.setenv("RAGEPILOT_APEX_OBSERVER", "uni")
  c, cs = setup_mode("apex")
  cs.vEgo = 28.2
  a = c.camry_lane
  sign = 1 if moving == 2 else -1
  for f in range(99):
    width = (2.976 if 60 <= f < 77 else 3.120) + growth*max(0, f-97)
    m = road(f, moving, width=width, offset=sign*(width-2.976)/2, near=.99, other=.99)
    m.position.y = [-.04*min(1., x/12.5) for x in m.position.x]
    for i in range(5*f, 5*f+5):
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
      if f < 98:
        assert a.memory.left_out is None
      else:
        assert a.memory.left_out == moving-1


@pytest.mark.parametrize("moving", [1, 2])
@pytest.mark.parametrize("share", [0., .5])
def test_paint_already_receding_at_long_crossing(monkeypatch, moving, share):
  from math import sin

  monkeypatch.setenv("RAGEPILOT_APEX_OBSERVER", "uni")
  c, cs = setup_mode("apex")
  cs.vEgo = 28.2
  a = c.camry_lane
  sign = 1 if moving == 2 else -1
  for f in range(132):
    width = 2.976 if 60 <= f < 77 else 3.120
    noise = .012*sin((f-60)*.47+3.)
    offset = sign*((width-2.976)/2+share*noise)
    m = road(f, moving, width=width+noise, offset=offset, near=.99, other=.99)
    m.position.y = [-.04*min(1., x/12.5) for x in m.position.x]
    for i in range(5*f, 5*f+5):
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
      if f >= 60:
        assert a.active and a.weight == 1. and a.runs == 1
        assert a.memory.left_out is None and a.lines.side == 0, f


@pytest.mark.parametrize("moving", [1, 2])
@pytest.mark.parametrize("skipped", [1, 4, 7])
def test_one_stripe_interval_keeps_the_width_before_the_dip(monkeypatch, moving, skipped):
  # Following one stripe for a moment leaves a gap in the pair history.
  monkeypatch.setenv("RAGEPILOT_APEX_OBSERVER", "uni")
  c, cs = setup_mode("apex")
  cs.vEgo = 28.2
  a = c.camry_lane
  sign = 1 if moving == 2 else -1
  for f in range(132):
    dip = 60 <= f < 78
    spread = dip and f < 60 + skipped
    width = 2.976 if dip else 3.120
    m = road(f, moving, width=width, offset=sign*(width-2.976)/2, near=.99, other=.99)
    m.position.y = [-.04*min(1., x/12.5) for x in m.position.x]
    if spread:
      line = m.laneLines[moving]
      line.y = [y+sign*.45*max(0., x-10.)/20. for x, y in zip(line.x, line.y)]
    for i in range(5*f, 5*f+5):
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
      if f >= 60:
        assert a.active and a.weight == 1. and a.runs == 1, f
      if f >= 82:
        assert a.memory.left_out is None and a.lines.side == 0, f
