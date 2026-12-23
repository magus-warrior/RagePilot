"""Closed-loop check of the Camry centering supplement. No vehicle interfaces or messaging.

Run with PYTHONPATH=. python3 tools/ragepilot_centering_sim.py from the checkout.
Use --compare to run v21 and the current two-line selector on identical seeds.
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
from openpilot.selfdrive.toad_modeld.camry_lane_reference import CamryLaneReference
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery
from openpilot.tools.ragepilot_offline.steady_centering import SteadyPathRecovery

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
        jitter=.015, wander=.03, mismatch=.03, enabled=True, events=(), controller="v21"):
  """Return per-tick samples of (offset m, supplement m/s², total command m/s²)."""
  random = Random(seed)
  if controller not in ("v21", "current"):
    raise ValueError("unknown centering controller")
  lane = CamryLaneReference(bend_entry=True) if controller == "current" else None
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


def compare():
  print("Mean of three matched runs after 20 s. Curvature targets only. No wheel or torque simulation.")
  for speed in (20., 27.):
    for controller in ("v21", "current"):
      rows = [score(run(speed=speed, controller=controller, seed=seed)) for seed in (1, 2, 3)]
      result = {key: mean(row[key] for row in rows) for key in rows[0]}
      print(f"{controller:8s} {speed:.0f} m/s  mean absolute offset {result['mean_abs_cm']:5.2f} cm  "
            f"RMS {result['rms_offset_cm']:5.2f} cm  within 5 cm {result['inside_5cm_pct']:5.1f}%  "
            f"outside 10 cm {result['outside_10cm_pct']:5.1f}%")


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
