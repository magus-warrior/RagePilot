"""Synthetic closed-loop comparison. No vehicle interfaces or messaging.

Run with PYTHONPATH=. python3 tools/ragepilot_sim.py from the checkout.
A straight-road model tracks a deliberately biased path. The virtual car
has a delayed steering response and ideal lane perception. This does not
model actual Camry steering, road banking, or learned policy feedback.
"""
from collections import deque
from itertools import product
from math import atan, sin, tan, isfinite
from statistics import mean
from types import SimpleNamespace as NS

from openpilot.selfdrive.frogpilot.centering_shadow import CenteringShadow

DT = .05
WHEELBASE = 2.8  # synthetic bicycle, metres


def run(speed, delay, bias, scenario, enabled):
  tracker = CenteringShadow()
  queue = deque([0.] * round(delay / DT))
  lateral, heading, wheel = bias, 0., 0.
  samples = []
  xs = [0., 5., 10., 15., 20., 25., 30., 35.]
  for n in range(600):
    t = n * DT
    event = 8. <= t < 13.
    widening = scenario == 'merge' and event
    missing = scenario == 'loss' and event
    def line(y, spread=0.):
      return NS(x=xs, y=[y-lateral-x*heading+spread*x for x in xs])
    # A model that gradually returns to its preferred lateral offset.
    path = NS(x=xs, y=[(bias-lateral-x*heading)*min(1., x/12.) for x in xs])
    scene = NS(frameId=n, position=path, laneLines=[None, line(-1.8), line(1.8, .055 if widening else 0.)],
               laneLineProbs=[0., .1 if missing and bias < 0 else .96, .1 if missing and bias >= 0 else .96],
               laneLineStds=[0., .12, .12], meta=NS(turnDirection='none', laneChangeState='off'))
    estimate = tracker.update(scene, now=t+1., model_time=t+1., speed=speed, curvature=0., model_valid=True,
                              active=True, override=False, blinker=False, limited=False)
    shift = estimate['shift_right_m'] if enabled else 0.
    if widening or (missing and t >= 9.1):
      assert shift == 0.
    # Virtual preview controller and delayed road wheel.
    look = max(12., speed*2.0)
    aim = bias + shift - lateral - look*heading
    queue.append(atan(2*WHEELBASE*aim / look**2))
    wheel += DT/.15 * (queue.popleft()-wheel)
    lateral += speed*sin(heading)*DT
    heading += speed*tan(wheel)/WHEELBASE*DT
    assert isfinite(lateral)
    samples.append(lateral)
  return samples


if __name__ == '__main__':
  for case in ('steady', 'loss', 'merge'):
    result = []
    for v, lag in product((10., 20., 30.), (.1, .3, .5)):
      baseline = run(v, lag, .27, case, False)
      a = run(v, lag, .27, case, True)
      b = run(v, lag, -.27, case, True)
      assert max(abs(x+y) for x, y in zip(a, b)) < 1e-8
      assert all(abs(x-.27)<1e-8 for x in baseline)
      tail = a[-200:]
      result.append((mean(map(abs, tail)), max(tail)-min(tail), max(map(abs, a))))
    print(case, 'mean final 10s offset, worst final 10s span, peak excursion (m)',
          [round(x, 4) for x in (mean(r[0] for r in result), max(r[1] for r in result), max(r[2] for r in result))])


def width_experiment(side, delay, end):
  """Exercise temporary positioning in an idealized widening corridor.
  The layout and body envelope are synthetic, with no road calibration.
  """
  from openpilot.selfdrive.frogpilot.driver_choice import DriverChoice
  intent = DriverChoice()
  queue = deque([0.] * round(delay/DT))
  y = heading = wheel = widest = 0.
  previous_left = previous_right = 0.
  previous = None
  stopped = False
  closest = float('inf')
  for n in range(400):
    t = DT*n
    half_width = 1.8 + min(t, 4.)*.08
    if end == 'narrow':
      half_width -= min(.32, max(0., t-4.)*.18)
    visible = end != 'missing' or t < 3.
    # The timer picks a preference. Geometry determines when it expires.
    left, right = half_width+y-.95, half_width-y-.95
    closest = min(closest, left, right)
    growing = previous is None or half_width > previous
    closing = previous is not None and (left < previous_left or right < previous_right)
    previous, previous_left, previous_right = half_width, left, right
    stopped |= not visible or not growing or closing or min(left, right) < .45
    pressed = .6 <= t < .8 and side != 0
    choice = intent.update(1+t, None if stopped else ('width', 'center'), pressed, -side if pressed else 0.)
    target = 0.
    if choice and choice['preference'] in ('left','right'):
      target = min(.12, max(0., right-.45)) if choice['preference']=='right' else -min(.12, max(0., left-.45))
    if t >= (3. if end == 'missing' else 4.05):
      assert target == 0.
    speed = 20.
    look = speed*2.
    queue.append(atan(2*WHEELBASE*(target-y-look*heading)/look**2))
    wheel += DT/.15 * (queue.popleft()-wheel)
    y += speed*sin(heading)*DT
    heading += speed*tan(wheel)/WHEELBASE*DT
    widest = max(widest, abs(y))
  assert closest >= .45 and abs(y) < .01
  assert (widest > 0) == (side != 0)
  return closest, widest


if __name__ == '__main__':
  trials = [width_experiment(*args) for args in product((-1, 0, 1), (.1, .3, .5), ('flat', 'narrow', 'missing'))]
  print(len(trials), 'width trials, minimum edge gap and peak displacement (m)',
        round(min(x for x, _ in trials), 3), round(max(y for _, y in trials), 3))
