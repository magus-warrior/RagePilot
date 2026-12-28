"""Offline Camry model-only torque comparison on synchronized replay frames.

Inputs are JSON arrays from a common camera replay. Each row contains idx,
camera_time, speed (m/s), lat and plan_lat (smoothed lateral acceleration in
m/s²), left and right lane probabilities. No messaging, live Params or CAN.
The fixed steering measurement isolates the command calculation. It cannot
predict how far the car would move. Reference models are comparisons, not labels.
"""
import argparse
import json
import math
from pathlib import Path
from statistics import mean
from types import SimpleNamespace as NS

from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.controls.lib.ragepilot_camry import RagePilotController
from openpilot.selfdrive.frogpilot.ragepilot import RAGEPILOT_FINGERPRINT


def compare_inputs(reference, rows):
  if len(reference) != len(rows) or len(rows) <= 20:
    raise ValueError('Expected equal frame counts and more than one second of inputs')
  for i, (ref, row) in enumerate(zip(reference, rows)):
    if any(ref[key] != row[key] for key in ('idx', 'camera_time', 'speed')):
      raise ValueError(f'Unmatched input at frame {i}')
    if i and (row['idx'] != rows[i-1]['idx'] + 1 or not .04 < row['camera_time'] - rows[i-1]['camera_time'] < .06):
      raise ValueError(f'Discontinuous replay at frame {i}')
    if not all(math.isfinite(row[k]) for k in ('speed', 'lat', 'plan_lat', 'left', 'right', 'camera_time')):
      raise ValueError('Invalid frame')
    if row['speed'] <= 0 or not all(0 <= row[k] <= 1 for k in ('left', 'right')):
      raise ValueError('Invalid speed or confidence')


def replay(rows, source='lat', delay=.42):
  # Standard torque fixture, flat road, zero measured curvature, no driver input.
  tune = NS(kp=1., latAccelFactor=2.35, latAccelOffset=0., friction=.12, steeringAngleDeadzoneDeg=0.)
  cp = NS(carName='toyota', carFingerprint=RAGEPILOT_FINGERPRINT, lateralTuning=NS(which=lambda: 'torque', torque=tune),
          steerLimitTimer=.4, steerActuatorDelay=.12, passive=False)
  cs = NS(steeringPressed=False, steeringTorque=0., steeringTorqueEps=0., steeringRateDeg=0., canValid=True,
          steeringAngleDeg=0., gearShifter='drive', leftBlinker=False, rightBlinker=False, standstill=False,
          steerFaultTemporary=False, steerFaultPermanent=False, leftBlindspot=False, rightBlindspot=False,
          brakePressed=False, gasPressed=False)
  controller = RagePilotController(cp, None, mode='apex')
  params = NS(angleOffsetDeg=0., roll=0.)
  vm = NS(calc_curvature=lambda *args: 0.)
  previous = 0.
  torque = []
  for row in rows:
    cs.vEgo = row['speed']
    target = row[source] / cs.vEgo**2
    m = NS(action=NS(desiredCurvature=target), laneLineProbs=[0., row['left'], row['right']],
           meta=NS(laneChangeState='off', turnDirection='none'))
    for _ in range(5):
      previous, clipped = clip_curvature(cs.vEgo, previous, target, planner_curves=True)
      cmd, _, _ = controller.update(True, cs, vm, params, False, previous, clipped, delay, None, m, None, fresh_inputs=True)
      if not math.isfinite(cmd):
        raise ValueError('Invalid torque')
      torque.append(cmd)
  return torque[100:]


def difference(a, b):
  return mean(abs(x-y) for x, y in zip(a, b, strict=True))


def score(directory):
  cases = {p.stem: json.loads(p.read_text()) for p in sorted(directory.glob('*.json'))
           if p.stem.startswith(('toad-', 'north-dakota')) and not p.stem.endswith('.progress')}
  refs = ('toad-macrostiff', 'toad-south-carolina')
  for rows in cases.values():
    compare_inputs(cases[refs[0]], rows)
  traces = {name: replay(rows) for name, rows in cases.items()}
  traces['tsf-plan-only'] = replay(cases['toad-tsf-do'], 'plan_lat')
  print('case  MAE_vs_MacroStiff  MAE_vs_SouthCarolina  mean_step  peak_abs_torque')
  for name, t in traces.items():
    print(name, *(round(difference(t, traces[r]), 5) for r in refs),
          round(difference(t[1:], t[:-1]), 5), round(max(map(abs, t)), 5))


def sensitivity(directory):
  """Fixed-speed scenarios. With constant speed, v11 lateral acceleration scales
  linearly with speed. The v15 direct head already outputs acceleration.
  This rescaling would be invalid for a changing-speed trace.
  """
  refs = ('toad-macrostiff', 'toad-south-carolina')
  cases = {name: json.loads((directory / (name + '.json')).read_text())
           for name in (*refs, 'toad-tsf-do', 'toad-tsf-do0.39')}
  base = cases['toad-tsf-do']
  for rows in cases.values():
    compare_inputs(base, rows)
  if len({row['speed'] for row in base}) != 1:
    raise ValueError('Sensitivity analysis requires a fixed speed')
  print('speed_mps  case  mean_reference_difference  mean_step  peak_abs_torque')
  for speed in (12., 13., 14., 15., 17., 19.):
    scale = speed / base[0]['speed']
    reference = [replay([dict(row, speed=speed, lat=row['lat']*scale) for row in cases[name]]) for name in refs]
    for name, weight in (('direct', 0.), ('shorter', 0.), ('blend', .5), ('plan', 1.)):
      rows = cases['toad-tsf-do0.39'] if name == 'shorter' else base
      trace = replay([dict(r, speed=speed, lat=(1-weight)*r['lat'] + weight*r['plan_lat']*scale) for r in rows])
      delta = mean(difference(trace, ref) for ref in reference)
      print(speed, name, round(delta, 5), round(difference(trace[1:], trace[:-1]), 5), round(max(map(abs, trace)), 5))


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('directory', type=Path)
  parser.add_argument('--sensitivity', action='store_true')
  args = parser.parse_args()
  score(args.directory)
  if args.sensitivity:
    sensitivity(args.directory)
