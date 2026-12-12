#!/usr/bin/env python3
"""One read-only Camry monitor. Send JSON lines to a file and analyze that file from multiple terminals."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import struct
import time

from cereal import messaging
from openpilot.selfdrive.frogpilot.diagnostics import diagnostic_car_state, finite, lane_position

# msgq/msgq.h in this checkout. Exceeding NUM_READERS resets all readers.
NUM_READERS = 15
SERVICES = ('frogpilotCarState', 'carControl', 'carOutput', 'controlsState', 'modelV2',
            'liveLocationKalman', 'liveCalibration', 'cameraOdometry', 'longitudinalPlan')


def check_queues(root):
  for key in SERVICES:
    with (root / key).open('rb') as f:
      header = f.read(8)
    if len(header) != 8 or struct.unpack('=Q', header)[0] >= NUM_READERS:
      raise RuntimeError(f'{key} has no available reader slot. Use the existing recording.')


def snapshot(sm, now):
  ages = {k: round((now - sm.logMonoTime[k]) / 1e6, 2) for k in SERVICES}
  bad = [k for k in SERVICES if not sm.all_checks([k]) or not 0 <= ages[k] <= (600 if k == 'liveCalibration' else 150)]
  cs = diagnostic_car_state(sm)
  row = dict(t=time.time(), age_ms=ages, invalid=bad)
  if 'controlsState' not in bad:
    row['alert'] = sm['controlsState'].alertType
  if 'liveLocationKalman' not in bad:
    loc = sm['liveLocationKalman']
    row.update(inputs_ok=loc.inputsOK, sensors_ok=loc.sensorsOK, gps_ok=loc.gpsOK)
    roll = loc.orientationNED
    if roll.valid and len(roll.value) and len(roll.std):
      row.update(roll=finite(roll.value[0]), roll_std=finite(roll.std[0]))
  if cs is None or not cs.canValid:
    if 'frogpilotCarState' not in bad:
      bad.append('frogpilotCarState')
  if bad:
    return row
  cc, out, c, model, plan = (sm[k] for k in ('carControl', 'carOutput', 'controlsState', 'modelV2', 'longitudinalPlan'))
  row.update(frame=model.frameId, lane=lane_position(model), path_y=[finite(y) for y in model.position.y],
             path_x=[finite(x) for x in model.position.x], lat=cc.latActive, long=cc.longActive, speed=finite(cs.vEgo),
             angle=finite(cs.steeringAngleDeg), torque=finite(cs.steeringTorque), driver=cs.steeringPressed,
             brake=cs.brakePressed, gas=cs.gasPressed, signal=cs.leftBlinker or cs.rightBlinker,
             desired=finite(c.desiredCurvature), curvature=finite(c.curvature), request=finite(cc.actuators.steer),
             output=finite(out.actuatorsOutput.steer), target_can=finite(out.actuatorsOutput.toadPilotHighTorqueTargetCan),
             output_can=finite(out.actuatorsOutput.steerOutputCan), should_stop=plan.shouldStop,
             accel_target=finite(plan.aTarget), accel_request=finite(cc.actuators.accel), accel=finite(cs.aEgo))
  return row


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--seconds', type=int, default=300)
  args = parser.parse_args()
  root = Path('/dev/shm') / os.environ.get('OPENPILOT_PREFIX', '')
  try:
    with (root / 'ragepilot-watch.lock').open('a') as lock:
      fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
      check_queues(root)
      sm = messaging.SubMaster(list(SERVICES), poll='modelV2')
      end = time.monotonic() + args.seconds
      while time.monotonic() < end:
        sm.update(200)
        print(json.dumps(snapshot(sm, time.monotonic_ns()), allow_nan=False, separators=(',', ':')), flush=True)
  except BlockingIOError:
    parser.error('The monitor is already running. Read its JSON lines instead.')
  except (OSError, RuntimeError) as error:
    parser.error(str(error))


if __name__ == '__main__':
  main()
