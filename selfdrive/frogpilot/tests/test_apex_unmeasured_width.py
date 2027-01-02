"""One clear stripe in a lane whose width was never measured, as in a wide curb lane."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_memory import drive, road


def curb_lane(f, faded, gap=2.06, move=0.):
  """gap is the distance from the car to the only visible stripe. move shifts that stripe outward."""
  steady = 3-faded
  sign = -1. if steady == 1 else 1.
  m = road(f, faded, offset=0., width=3.2, other=.05)
  m.laneLines[steady].y = [sign*(gap+move)-.04]*len(m.laneLines[steady].x)
  m.roadEdges[steady-1].y = [sign*(gap+move+1.6)-.04]*len(m.roadEdges[steady-1].x)
  m.roadEdges[faded-1].y = [-sign*2.4-.04]*len(m.roadEdges[faded-1].x)
  return m


@pytest.mark.parametrize('faded', [1, 2])
@pytest.mark.parametrize('gap', [1.9, 2.06, 2.25])
def test_a_wide_unmeasured_lane_does_not_release(monkeypatch, faded, gap):
  rows, a = drive(monkeypatch, lambda f: curb_lane(f, faded, gap), 100)
  start = next(i for i, r in enumerate(rows) if r[0])
  assert start <= 60 and all(r[0] for r in rows[start:])
  assert all(r[1] == 1. for r in rows[start+100:])
  assert a.memory.width_at is None and max(abs(r[2]) for r in rows[start:]) < .01


@pytest.mark.parametrize('faded', [1, 2])
def test_paint_jitter_keeps_the_stripe(monkeypatch, faded):
  rows, _ = drive(monkeypatch, lambda f: curb_lane(f, faded, move=.06*(-1)**f), 100)
  assert all(r[0] and r[1] == 1. for r in rows[200:])


@pytest.mark.parametrize('faded', [1, 2])
@pytest.mark.parametrize('jump', [.7, 1.5])
def test_a_jump_to_other_paint_still_loses_its_vote(monkeypatch, faded, jump):
  seen = []
  def make(f):
    return curb_lane(f, faded, move=jump if f >= 50 else 0.)
  rows, a = drive(monkeypatch, make, 100, after=lambda c, cs: seen.append((c.camry_lane.hysteresis, c.camry_lane.memory.trust)))
  # Row 250 is the first tick with the other paint in view.
  assert rows[249][0] and all(h == 'coast' and t < .15 for h, t in seen[52:70])
  end = next(i for i, r in enumerate(rows) if i >= 250 and not r[0])
  assert end <= 250+5*26


@pytest.mark.parametrize('faded', [1, 2])
def test_paint_close_to_the_car_still_moves_it_away(monkeypatch, faded):
  rows, _ = drive(monkeypatch, lambda f: curb_lane(f, faded, gap=1.35), 60)
  sign = 1. if faded == 2 else -1.
  assert rows[-1][0] and sign*rows[-1][2] == pytest.approx(3.09/2-1.35, abs=.01)


@pytest.mark.parametrize('faded', [1, 2])
def test_driver_takes_over_at_once(monkeypatch, faded):
  rows, _ = drive(monkeypatch, lambda f: curb_lane(f, faded), 60, after=lambda c, cs: setattr(cs, 'steeringPressed', True))
  assert rows[199][0] and not any(r[0] for r in rows[200:])


@pytest.mark.parametrize('faded', [1, 2])
def test_a_car_pushed_off_its_place_is_brought_back(monkeypatch, faded):
  """The stripe is 30 cm further away and the path closes that gap ahead."""
  toward = -1. if faded == 2 else 1.
  def make(f):
    m = curb_lane(f, faded, move=0. if f < 50 else min(.30, .02*(f-50)))
    if f >= 50:
      shift = min(.30, .02*(f-50))
      m.position.y = [y+toward*shift*min(1., x/20.) for x, y in zip(m.position.x, m.position.y)]
    return m
  rows, a = drive(monkeypatch, make, 80)
  assert rows[-1][0] and a.memory.width_at is None
  assert toward*rows[-1][2] == pytest.approx(.22, abs=.04)


@pytest.mark.parametrize('faded', [1, 2])
def test_a_stripe_spreading_from_the_path_gives_way_to_the_model(monkeypatch, faded):
  steady = 3-faded
  sign = -1. if steady == 1 else 1.
  def make(f):
    m = curb_lane(f, faded)
    if f >= 50:
      slope = min(.02, .001*(f-50))
      m.laneLines[steady].y = [y+sign*slope*x for x, y in zip(m.laneLines[steady].x, m.laneLines[steady].y)]
    return m
  rows, _ = drive(monkeypatch, make, 100)
  assert rows[249][1] == 1.
  assert not any(r[0] for r in rows[-50:])
  weights = [r[1] if r[0] else 0. for r in rows[250:]]
  assert max(a-b for a, b in zip(weights, weights[1:])) < .25


@pytest.mark.parametrize('faded', [1, 2])
@pytest.mark.parametrize('away', [True, False])
def test_only_a_model_pull_away_from_lone_paint_yields(monkeypatch, faded, away):
  outward = 1. if faded == 2 else -1.
  def make(f):
    m = curb_lane(f, faded)
    if f >= 50:
      m.action.desiredCurvature = (outward if away else -outward)*min(.30, .02*(f-50))/17.**2
    return m
  rows, _ = drive(monkeypatch, make, 75)
  assert rows[-1][0]
  assert rows[-1][1] < .5 if away else rows[-1][1] == 1.
