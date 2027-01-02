"""The bend fit can read a shallow bend as nearly straight, and the wheel answers late."""
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.toad_modeld.apex_observer import ApexObserver

V = 18.


def run(road, fit, sign=1, seconds=4., condition='consistent', std=.05, gap=None):
  """Hold the car to the fitted bend, so the lane direction shows the rest. road and fit in m/s² at a time."""
  o = ApexObserver()
  frames = []
  rate = offset = 0.
  lead = .5*min(25., max(10., .8*V))/V
  out = []
  for i in range(int(seconds*100)):
    now = 10.+i*.01
    wheel = sign*fit(now-10.)
    if i:
      rate += .01*(sign*road(now-10.)-wheel)
      offset += .01*rate
    if i % 5 == 0 and not (gap and gap[0] <= now-10. < gap[1]):
      g = NS(road_curvature=sign*fit(now-10.+lead)/V**2, lane_offset=offset, lane_slope=rate/V, condition=condition, max_line_std=std, confidence=.97)
      frames = (frames+[(now, g, g.road_curvature)])[-8:]
    o.update(now, frames[-1][0], V, wheel, offset, rate, frames, trusted=True, restart=i == 0, remember=1., push_limit=.3)
    goal = o.predict(now, V, wheel/V**2, wheel)[2]
    out.append((now-10., sign*goal, sign*getattr(o, 'missing', 0.)))
  return out, o


@pytest.mark.parametrize('sign', [-1, 1])
def test_turn_missing_from_the_fit_is_added(sign):
  out, o = run(lambda t: .13, lambda t: .03, sign)
  assert all(m == 0. for t, _, m in out if t < .75)
  held = [(g, m) for t, g, m in out if 1.2 <= t <= 2.]
  assert min(m for _, m in held) > .025
  assert max(m for _, m in held) <= .10
  # Never more than the road really turns.
  assert .07 < min(g for g, _ in held) and max(g for g, _ in held) < .14
  assert max(abs(b[1]-a[1]) for a, b in zip(out[130:], out[131:])) < .03


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('road', [0., .13, .6])
def test_a_correct_fit_is_left_alone(sign, road):
  out, _ = run(lambda t: road, lambda t: road, sign)
  assert max(abs(m) for *_, m in out) < 1e-6
  assert max(abs(g-road) for _, g, _ in out) < 1e-6


@pytest.mark.parametrize('sign', [-1, 1])
def test_a_changing_bend_does_not_use_the_last_second(sign):
  # The fit is .1 short before the bend. That says nothing about the bend.
  out, _ = run(lambda t: .1+.5*max(0., min(1., t-2.)), lambda t: .5*max(0., min(1., t-2.)), sign, seconds=3.)
  assert max(m for t, _, m in out if t < 1.5) > .02
  assert all(m == 0. for t, _, m in out if 2.1 <= t <= 2.9)


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('reverse', [False, True])
def test_the_request_leads_a_changing_bend(sign, reverse):
  # .6 m/s³ either way: the request is for the bend under the car when the wheel answers.
  bend = (lambda t: .6-.6*max(0., min(2., t-1.))) if reverse else (lambda t: .6*max(0., min(1., t-1.)))
  out, o = run(bend, bend, sign, seconds=3.)
  for t, goal, _ in out:
    if 1.2 <= t <= 1.5:
      lag = .1  # the median of three frames, then up to one frame of age
      assert abs(goal-bend(t+o.DELAY+.13-.5*lag)) < .6*lag
      assert abs(goal-bend(t)) > .6*(o.DELAY+.01)


@pytest.mark.parametrize('condition, std', [('single', .05), ('split', .05), ('consistent', .16)])
def test_one_line_or_loose_lines_change_nothing(condition, std):
  bend = lambda t: .6*max(0., min(1., t-1.))
  out, o = run(lambda t: bend(t)+.1, bend, condition=condition, std=std, seconds=3.)
  assert all(m == 0. for *_, m in out)
  precise, _ = run(lambda t: bend(t)+.1, bend, seconds=3.)
  assert max(b[1]-a[1] for a, b in zip(out, precise)) > .03


def test_a_camera_gap_starts_the_comparison_over():
  out, _ = run(lambda t: .13, lambda t: .03, gap=(2., 2.25))
  assert next(m for t, _, m in out if t >= 1.9) > 0.
  assert all(m == 0. for t, _, m in out if 2.27 <= t <= 2.95)
