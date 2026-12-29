"""Exercise the live confidence preference through the Apex controller."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import record, setup_mode, tick


@pytest.fixture
def drive(monkeypatch):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  assert c.camry_lane.memory is not None

  def run(ticks, pct, left, right):
    c.lane_confidence_pct = pct
    for i in ticks:
      m = road(i//5, other=left, near=right)
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
    return c.camry_lane

  return run


@pytest.mark.parametrize('pct', [61, 75, 90])
def test_each_marking_must_reach_the_selected_floor(drive, pct):
  floor = pct/100.
  a = drive(range(100), pct, floor-.001, floor-.001)
  assert not a.active and not a.memory.ready and a.memory.width is None
  a = drive(range(100, 200), pct, floor, floor)
  assert a.active and a.memory.pair is not None
  a = drive([200], pct, floor-.001, floor-.001)
  assert not a.active and not a.memory.ready


@pytest.mark.parametrize('weak', [1, 2])
def test_only_the_eligible_marking_votes(drive, weak):
  a = drive(range(100), 80, .95, .95)
  assert a.active and a.memory.pair is not None
  learned = a.memory.width_at
  left, right = (.799, .80) if weak == 1 else (.80, .799)
  a = drive(range(100, 150), 80, left, right)
  assert a.active and a.memory.side == 3-weak and a.memory.pair is None
  assert a.memory.width_at == learned


@pytest.mark.parametrize('old,new', [(60, 90), (90, 75), (75, 60)])
def test_live_setting_change_restarts_confirmation_even_on_a_repeated_frame(drive, old, new):
  a = drive(range(101), old, .95, .95)
  assert a.active and a.memory.width_frames > 5
  a = drive(range(101, 105), new, .95, .95)
  assert not a.active and not a.holding and not a.memory.ready
  assert a.memory.width_frames <= 1 and not a.widths
  a = drive(range(105, 205), new, .95, .95)
  assert a.active and a.memory.pair is not None


def test_minimum_preserves_probability_and_precision_weighting(drive):
  a = drive(range(100), 60, .55, .95)
  assert a.active and a.memory.pair is not None
  assert a.memory.balance == pytest.approx(.55/.95)


def test_invalid_setting_uses_ninety_percent(drive):
  a = drive(range(100), 59, .89, .89)
  assert not a.active and not a.memory.ready
