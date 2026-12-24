"""Closed-loop check of the Camry centering supplement. No vehicle interfaces or messaging.

Run with PYTHONPATH=. python3 tools/ragepilot_centering_sim.py from the checkout.
Use --compare to run v21, the v59 lane reference and the current smoothed one on identical seeds.
This exercises curvature selection. It does not simulate Toyota torque feedback.

The v21 SteadyPathRecovery runs at 100 Hz against a synthetic driving model at
20 Hz. The synthetic model behaves like a spring and damper around its own
preferred lane position, which can sit beside the painted midpoint. That is the
case a centering supplement has to handle: once the car is moved, the model
plans its way back. Lane paint jitters and wanders, steering lags, and the
returned steering command sometimes differs from the request.

This is a design check only. It does not model the Camry's steering rack, road
crown, banking or the learned driving policy. The spring rate, damping and lag
are swept because the real values are unknown.
"""
import argparse
from collections import deque
from itertools import product
from math import sqrt
from random import Random
from statistics import mean
from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.ragepilot_camry import SteadyLaneReference
from openpilot.selfdrive.toad_modeld.camry_lane_reference import CamryLaneReference
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery
from openpilot.tools.ragepilot_offline.steady_centering import SteadyPathRecovery

DT = .01
# v59 is the lane reference before the smoothed estimate. "current" is what the car runs.
LANES = dict(v21=None, v59=lambda: CamryLaneReference(bend_entry=True), current=SteadyLaneReference)
XS = [192. * (i / 32.)**2 for i in range(33)]
OFF = NS(laneChangeState='off', turnDirection='none')


def ahead(curvature, step=2.):
  """Lateral position of a line whose curvature varies with distance ahead."""
  ys, slope, y, x = [], 0., 0., 0.
  for target in XS:
    while x < target:
      d = min(step, target - x)
      k = curvature(x + .5 * d)
      y += slope * d + .5 * k * d * d
      slope += k * d
      x += d
    ys.append(y)
  return ys


def scene(frame, offset, heading, preferred, width, reach, noise, prob=.97, tilt=0., curve=0.):
  """Lane lines and planned path in the car frame, positive right."""
  # curve is the road's curvature as the camera reads it, 1/m, positive right.
  # It may be a function of distance ahead in metres, so the lines show a
  # bend before the car is in it.
  bend = ahead(curve) if callable(curve) else [.5 * curve * x * x for x in XS]
  center = [offset - .04 + noise + x * (heading + tilt) + y for x, y in zip(XS, bend)]
  line = [offset - preferred + x * heading + y for x, y in zip(XS, bend)]
  # A critically damped approach to the model's preferred line.
  path = [y * (1. - (1. + x / reach) * 2.718281828**(-x / reach)) for x, y in zip(XS, line)]
  series = lambda ys: NS(x=XS, y=ys)
  return NS(frameId=frame, meta=OFF, position=series(path),
            laneLines=[None, series([c - width / 2 for c in center]), series([c + width / 2 for c in center]), None],
            laneLineProbs=[0., prob, prob, 0.], laneLineStds=[0., .12, .12, 0.])


def run(speed=27., preferred=.22, rate=.6, damping=.9, delay=.25, seconds=120., seed=1,
        jitter=.015, wander=.03, mismatch=.03, enabled=True, events=(), controller="v21", tilt=0., push=0., bend=None, preview=False):
  """Return per-tick samples of (offset m, supplement m/s², total command m/s²).

  bend is a pair of functions of seconds since the start. They give the road's
  lateral acceleration, positive right, as it is and as the camera reads it.
  """
  road, seen = bend or ((lambda _: 0.),) * 2
  random = Random(seed)
  if controller not in LANES:
    raise ValueError("unknown centering controller")
  lane = LANES[controller]() if LANES[controller] else None
  recovery = ModelPathRecovery() if lane else SteadyPathRecovery()
  previous = 0.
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
      # tilt is frame-to-frame error in the measured lane direction, in radians.
      model = scene(n // 5, offset, heading, preferred, 3.5, speed / rate, noise, .4 if faded else .97,
                    tilt * random.gauss(0., 1.) if tilt else 0.,
                    (lambda x: seen(t - 10. + x / speed) / speed**2) if preview else seen(t - 10.) / speed**2)
      # Positive curvature is a right turn, which reduces a left offset.
      raw = rate**2 * (offset - preferred) / speed**2 + 2. * damping * rate * heading / speed + seen(t - 10.) / speed**2
      action += (1. - 2.718281828**(-.05 / .1)) * (raw - action)
      stamp = t
    # Bursts of unequal request and return, as on a rate-limited ramp.
    if mismatched:
      mismatched -= 1
    elif random.random() < mismatch * DT / .05:
      mismatched = random.choice((2, 5, 12))
    paired = not mismatched
    model.action = NS(desiredCurvature=action)
    inputs = dict(speed=speed, curvature=action, now=t, model_time=stamp, model_valid=True, enabled=enabled,
                  active=True, override=hands, blinker=blinker, conditional=True, clearance_allowed=True,
                  confidence_pct=70, driver_time=t, driver_torque=0.)
    feedback = recovery.feedback
    if lane is None:
      command = recovery.update(model, limited=not paired, matched_output=paired, **inputs)
      feedback.can_keep_observation = feedback.fresh_return = True
      feedback.previous_exact = paired
    else:
      # There is no torque plant. Provide a timed pair of zero publications
      # and turn each simulated mismatch into a failed return check.
      packet = NS(steer=0., steerOutputCan=0, toadPilotHighTorqueTargetCan=0 if paired else 25, toadPilotSteerRequest=True)
      blocked, matched, _ = feedback.check(packet, t-.004, t, True, not paired)
      fallback = recovery.update(model, limited=blocked, matched_output=matched, midpoint_allowed=True, lane_first=True, **inputs)
      selected = lane.choose(model, speed, stamp, t, recovery, ready=enabled and not hands and not blinker,
                             paired=matched, blocked=blocked, previous=previous, measured=actual, fallback=fallback, clearance=True)
      command, _ = clip_curvature(speed, previous, selected, planner_curves=True)
      previous = command
      feedback.record(t, 0., True)
    pipe.append(command)
    actual += DT / .15 * (pipe.popleft() - actual)
    if hands:
      actual = 0.  # The driver holds the wheel straight.
    # push is a steady sideways acceleration to the left, such as road crown.
    # Heading and offset are relative to the lane, so the road's own turn acts the same way.
    heading -= (speed * actual - (push + road(t - 10.)) / speed) * DT
    offset += speed * heading * DT
    samples.append((offset, (command - action) * speed**2, command * speed**2))
  return samples


def score(samples, skip=20.):
  tail = samples[round(skip / DT):]
  minutes = len(tail) * DT / 60.
  supplement = [s[1] for s in tail]
  steps = [abs(b - a) for a, b in zip(supplement, supplement[1:])]
  return dict(
    mean_abs_cm=100. * mean(abs(s[0]) for s in tail),
    inside_5cm_pct=100. * mean(abs(s[0]) <= .05 for s in tail),
    outside_10cm_pct=100. * mean(abs(s[0]) > .10 for s in tail),
    mean_offset_cm=100. * mean(s[0] for s in tail),
    rms_offset_cm=100. * sqrt(mean(s[0]**2 for s in tail)),
    # Nonzero departures from model curvature. With the current selector
    # these can include handoffs. They are not steering-wheel reversals.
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


def swings(samples, size=.06, skip=20.):
  """Reversals of the whole lateral request larger than size, per minute."""
  request = [s[2] for s in samples[round(skip / DT):]]
  high = low = request[0]
  heading = count = 0
  for value in request:
    high, low = max(high, value), min(low, value)
    if heading >= 0 and high - value > size:
      heading, count, high, low = -1, count + 1, value, value
    elif heading <= 0 and value - low > size:
      heading, count, high, low = 1, count + 1, value, value
  return count / (len(request) * DT / 60.)


def compare():
  print("Mean of three matched runs after 20 s. Curvature targets only. No wheel or torque simulation.")
  print("Lane direction error 0.002 rad per frame. Reversals are swings of the request above 0.06 m/s².")
  for title, extra in (("20 m/s", dict(speed=20.)), ("27 m/s", dict(speed=27.)),
                       ("20 m/s, steady 0.05 m/s² push left", dict(speed=20., push=.05))):
    for controller in LANES:
      runs = [run(controller=controller, seed=seed, tilt=.002, **extra) for seed in (1, 2, 3)]
      rows = [score(samples) for samples in runs]
      result = {key: mean(row[key] for row in rows) for key in rows[0]}
      print(f"{title:36s} {controller:8s} mean {result['mean_offset_cm']:5.1f} cm  mean absolute {result['mean_abs_cm']:5.2f} cm  "
            f"RMS {result['rms_offset_cm']:5.2f} cm  within 5 cm {result['inside_5cm_pct']:5.1f}%  "
            f"reversals/min {mean(map(swings, runs)):5.1f}")

  print("Largest offset through an eight second bend at 20 m/s, 0.4 m/s² unless stated.")
  ramp = lambda size, late=0.: lambda t: size * max(0., min(1., (t - late - 40.) / 1.5, (48. - t + late) / 1.5))
  for title, bend in (("read correctly", (ramp(.4), ramp(.4))), ("read at 85%", (ramp(.4), ramp(.34))),
                      ("read at 115%", (ramp(.4), ramp(.46))), ("read 0.2 s late", (ramp(.4), ramp(.4, .2))),
                      ("straight road read as 0.10 m/s²", (ramp(0.), ramp(.10)))):
    for controller in ("v59", "current"):
      runs = [run(controller=controller, seed=seed, tilt=.002, speed=20., seconds=70., bend=bend) for seed in (1, 2, 3)]
      peak = mean(max(abs(s[0]) for s in samples[round(40. / DT):round(60. / DT)]) for samples in runs)
      print(f"{title:36s} {controller:8s} largest offset {100. * peak:5.1f} cm")


def sweep():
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


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--compare', action='store_true', help='compare the v21 and current curvature selectors')
  if parser.parse_args().compare:
    compare()
  else:
    sweep()
