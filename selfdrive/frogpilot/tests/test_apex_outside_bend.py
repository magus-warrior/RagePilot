"""A firm bend that holds the car outside its lane center while the fitted bend reads low."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_firm_bend import V, drive_bend, exits


def held_out(monkeypatch, sign, *, top=.78, shift=.28, std=.04, press=False, ending=False):
  """The car settles shift meters outside center by frame 75 and stays there."""
  def change(n, m, cs):
    out = sign*shift*min(1., max(0., (n-52)/23.))
    k = sign*top/V**2
    for line in (*m.laneLines[1:3], *m.roadEdges):
      line.y = [y+out for y in line.y]
      if ending and n >= 75:
        line.y = [y-.5*k*max(0., x-12.)**2 for x, y in zip(line.x, line.y)]
    if n >= 75:
      m.laneLineStds[1] = std
      cs.steeringPressed = press
  return drive_bend(monkeypatch, sign, top, frames=100, change=change)


def most(rows):
  return max(row[3] for row in rows if row[1] and row[0] >= 78)


@pytest.mark.parametrize('sign', [-1, 1])
def test_correction_gets_room_to_bring_the_car_back(monkeypatch, sign):
  a, rows = held_out(monkeypatch, sign)
  assert a.active and a.weight == 1. and not exits(rows)
  assert 1.08 < most(rows) <= 1.6
  assert max(abs(y[3]-x[3]) for x, y in zip(rows, rows[1:])) <= .026


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('case', [dict(shift=.08), dict(shift=-.28), dict(top=.30)])
def test_ordinary_limit_otherwise(monkeypatch, sign, case):
  _, rows = held_out(monkeypatch, sign, **case)
  assert most(rows) <= 1.01


@pytest.mark.parametrize('sign', [-1, 1])
def test_extra_room_ends_when_the_bend_ends_ahead(monkeypatch, sign):
  _, rows = held_out(monkeypatch, sign, ending=True)
  # The request unwinds within .4 s of the first view of the end.
  assert max(row[3] for row in rows if row[1] and row[0] >= 83) <= 1.01


@pytest.mark.parametrize('sign', [-1, 1])
def test_driver_still_takes_over_at_once(monkeypatch, sign):
  a, rows = held_out(monkeypatch, sign, press=True)
  assert not a.active
  assert exits(rows)[0][0] <= 76
