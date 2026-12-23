"""Closed-loop check of the Camry centering supplement. No vehicle interfaces or messaging.

Run with PYTHONPATH=. python3 tools/ragepilot_centering_sim.py from the checkout.

The real ModelPathRecovery runs at 100 Hz against a synthetic driving model at
20 Hz. The synthetic model behaves like a spring and damper around its own
preferred lane position, which can sit beside the painted midpoint. That is the
case a centering supplement has to handle: once the car is moved, the model
plans its way back. Lane paint jitters and wanders, steering lags, and the
returned steering command sometimes differs from the request.

This is a design check only. It does not model the Camry's steering rack, road
crown, banking or the learned driving policy. The spring rate, damping and lag
are swept because the real values are unknown.
"""
from collections import deque
from itertools import product
from math import sqrt
from random import Random
from statistics import mean
from types import SimpleNamespace as NS

from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery

DT = .01
XS = [192. * (i / 32.)**2 for i in range(33)]
OFF = NS(laneChangeState='off', turnDirection='none')


def scene(frame, offset, heading, preferred, width, reach, noise, prob=.97):
  """Lane lines and planned path in the car frame, positive right."""
  center = [offset - .04 + noise + x * heading for x in XS]
  line = [offset - preferred + x * heading for x in XS]
  # A critically damped approach to the model's preferred line.
  path = [y * (1. - (1. + x / reach) * 2.718281828**(-x / reach)) for x, y in zip(XS, line)]
  series = lambda ys: NS(x=XS, y=ys)
  return NS(frameId=frame, meta=OFF, position=series(path),
            laneLines=[None, series([c - width / 2 for c in center]), series([c + width / 2 for c in center]), None],
            laneLineProbs=[0., prob, prob, 0.], laneLineStds=[0., .12, .12, 0.])


def run(speed=27., preferred=.22, rate=.6, damping=.9, delay=.25, seconds=120., seed=1,
        jitter=.015, wander=.03, mismatch=.03, enabled=True, events=()):
  """Return per-tick samples of (offset m, supplement m/s², total command m/s²)."""
  random = Random(seed)
  recovery = ModelPathRecovery()
  pipe = deque([0.] * max(1, round(delay / DT)))
  # Start beside the model's line so an unstable synthetic plant shows itself.
  offset, heading, actual, slow = preferred + .10, 0., 0., 0.
  model, action, mismatched = None, 0., 0
  samples = []
  for n in range(round(seconds / DT)):
    t = 10. + n * DT
    hands = any(kind == 'driver' and a <= t - 10. < b for kind, a, b in events)
    blinker = any(kind == 'blinker' and a <= t - 10. < b for kind, a, b in events)
    faded = any(kind == 'paint' and a <= t - 10. < b for kind, a, b in events)
    if n % 5 == 0:
      # Correlated wander in the measured midpoint plus frame-to-frame jitter.
      slow += .05 / 2. * -slow + wander * sqrt(2 * .05 / 2.) * random.gauss(0., 1.)
      noise = slow + jitter * random.gauss(0., 1.)
      model = scene(n // 5, offset, heading, preferred, 3.5, speed / rate, noise, .4 if faded else .97)
      # Positive curvature is a right turn, which reduces a left offset.
      raw = rate**2 * (offset - preferred) / speed**2 + 2. * damping * rate * heading / speed
      action += (1. - 2.718281828**(-.05 / .1)) * (raw - action)
      stamp = t
    # Bursts of unequal request and return, as on a rate-limited ramp.
    if mismatched:
      mismatched -= 1
    elif random.random() < mismatch * DT / .05:
      mismatched = random.choice((2, 5, 12))
    paired = not mismatched
    command = recovery.update(
      model, speed=speed, curvature=action, now=t, model_time=stamp, model_valid=True, enabled=enabled,
      active=True, override=hands, blinker=blinker, limited=not paired, conditional=True, matched_output=paired,
      clearance_allowed=True, confidence_pct=70, driver_time=t, driver_torque=0.)
    recovery.feedback.can_keep_observation = recovery.feedback.fresh_return = True
    recovery.feedback.previous_exact = paired
    pipe.append(command)
    actual += DT / .15 * (pipe.popleft() - actual)
    if hands:
      actual = 0.  # The driver holds the wheel straight.
    heading -= speed * actual * DT
    offset += speed * heading * DT
    samples.append((offset, (command - action) * speed**2, command * speed**2))
  return samples


def score(samples, skip=20.):
  tail = samples[round(skip / DT):]
  minutes = len(tail) * DT / 60.
  supplement = [s[1] for s in tail]
  steps = [abs(b - a) for a, b in zip(supplement, supplement[1:])]
  return dict(
    mean_offset_cm=100. * mean(s[0] for s in tail),
    rms_offset_cm=100. * sqrt(mean(s[0]**2 for s in tail)),
    # Separate bursts of supplemental steering.
    starts_per_min=sum(1 for a, b in zip(supplement, supplement[1:]) if a == 0. and b != 0.) / minutes,
    # Releases that drop more than 0.01 m/s² in one 10 ms tick.
    snaps_per_min=sum(1 for step in steps if step > .01) / minutes,
    # Total back-and-forth of the supplement.
    travel_per_min=sum(steps) / minutes,
    worst_jerk=max(steps) / DT,
  )


def report(title, **kwargs):
  rows = [score(run(seed=seed, **kwargs)) for seed in (1, 2, 3)]
  merged = {key: mean(row[key] for row in rows) for key in rows[0]}
  print(f"{title:34s} mean {merged['mean_offset_cm']:6.1f} cm  rms {merged['rms_offset_cm']:5.1f} cm  "
        f"bursts/min {merged['starts_per_min']:5.1f}  snaps/min {merged['snaps_per_min']:5.1f}  "
        f"travel {merged['travel_per_min']:5.2f} m/s²/min  worst jerk {max(r['worst_jerk'] for r in rows):6.2f} m/s³")
  return merged


if __name__ == '__main__':
  report('no supplement, 22 cm left', enabled=False)
  report('22 cm left', preferred=.22)
  report('22 cm right', preferred=-.22)
  report('35 cm left', preferred=.35)
  report('12 cm left', preferred=.12)
  report('model already centered', preferred=0.)
  report('clean signals, 22 cm left', jitter=0., wander=0., mismatch=0.)
  report('driver, blinker, faded paint', events=(('driver', 40., 44.), ('blinker', 60., 66.), ('paint', 80., 90.)))
  print('sweep of speed, model spring rate, damping and steering delay (22 cm left)')
  worst = dict(rms_offset_cm=0., snaps_per_min=0., travel_per_min=0., starts_per_min=0.)
  skipped = cases = 0
  for speed, rate, damping, delay in product((12., 20., 31.), (.25, .6, 1.2), (.6, 1.), (.1, .3, .5)):
    plant = dict(speed=speed, rate=rate, damping=damping, delay=delay, seconds=90.)
    alone = run(enabled=False, **plant)
    if max(abs(s[0] - .22) for s in alone[3000:]) > .12:
      skipped += 1  # The synthetic model cannot hold its own line with this lag.
      continue
    cases += 1
    result = score(run(**plant))
    for key in worst:
      worst[key] = max(worst[key], result[key])
  print(f'  {cases} cases, {skipped} skipped as unstable without any supplement')
  print('  worst case', {key: round(value, 2) for key, value in worst.items()})
