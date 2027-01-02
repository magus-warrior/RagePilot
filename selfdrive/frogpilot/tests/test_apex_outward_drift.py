"""A firm bend that carries the car outward while the fitted bend reads low."""
import pytest

from openpilot.selfdrive.toad_modeld.apex_observer import ApexObserver
from openpilot.selfdrive.frogpilot.tests.test_apex_firm_bend import V, drive_bend, exits

# The lines slide whatever the wheel does, so the estimate adds its full allowance.
MEASURED = ApexObserver.TURN_MAX


def drift_out(monkeypatch, sign, *, top=.78, model=.45, rate=.35, std=.04, press=False):
  """Both lines slide past the car at rate m/s from frame 70, outward when positive."""
  def change(n, m, cs):
    if n >= 70:
      for line in (*m.laneLines[1:3], *m.roadEdges):
        line.y = [y+sign*rate*((n-70)*.05+x/V) for x, y in zip(line.x, line.y)]
      m.laneLineStds[1] = std
      cs.steeringPressed = press
  return drive_bend(monkeypatch, sign, top, frames=88, model=model, change=change)


@pytest.mark.parametrize('sign', [-1, 1])
def test_outward_drift_gets_more_turn(monkeypatch, sign):
  a, rows = drift_out(monkeypatch, sign)
  assert a.active and a.weight == 1. and not exits(rows)
  assert max(row[3] for row in rows) > 1.18
  # The model is the limit until both lines show the car about 12 cm outside, then up to .30 past it.
  # The turn measured from the lane direction comes on top of both.
  assert all(row[3] <= row[4]+.01+MEASURED for row in rows if 75 <= row[0] <= 76)
  assert all(row[3] <= row[4]+.31+MEASURED for row in rows if row[0] > 76)
  # It builds without a jump.
  assert max(abs(y[3]-x[3]) for x, y in zip(rows, rows[1:])) <= .026


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('case', [dict(rate=.04), dict(rate=-.35), dict(std=.30), dict(press=True), dict(top=.30)])
def test_no_extra_turn_without_every_sign_of_it(monkeypatch, sign, case):
  _, rows = drift_out(monkeypatch, sign, **case)
  tracked = [row[3] for row in rows if row[1]]
  assert max(tracked) <= 1.09


@pytest.mark.parametrize('sign', [-1, 1])
def test_lines_alone_add_turn_only_once_well_outside(monkeypatch, sign):
  """The model asks for no more than the fitted bend."""
  a, rows = drift_out(monkeypatch, sign, model=0.)
  assert a.active and not exits(rows)
  assert max(row[3] for row in rows if row[0] <= 77) <= 1.01+MEASURED
  assert 1.18 < max(row[3] for row in rows) <= 1.41+MEASURED
  assert max(abs(y[3]-x[3]) for x, y in zip(rows, rows[1:])) <= .026
