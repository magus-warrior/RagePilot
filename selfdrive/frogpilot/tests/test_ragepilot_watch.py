import json
import struct
from unittest.mock import patch

import pytest
from cereal import car, messaging
from openpilot.tools import ragepilot_watch as watch


def test_monitor_refuses_a_full_queue_before_subscribing(tmp_path, monkeypatch):
  assert 'carState' not in watch.SERVICES
  for name in watch.SERVICES:
    (tmp_path / name).write_bytes(struct.pack("=Q", watch.NUM_READERS - 1))
  watch.check_queues(tmp_path)
  (tmp_path / 'controlsState').write_bytes(struct.pack("=Q", watch.NUM_READERS))
  monkeypatch.setenv("OPENPILOT_PREFIX", str(tmp_path))
  with patch('sys.argv', ['ragepilot_watch.py']), patch.object(messaging, 'SubMaster') as sub:
    with pytest.raises(SystemExit):
      watch.main()
    sub.assert_not_called()


def test_monitor_reports_invalid_calibration_and_discards_unusable_vehicle_state():
  class State(dict):
    alive = dict.fromkeys(watch.SERVICES, True)
    logMonoTime = dict.fromkeys(watch.SERVICES, 1_000_000_000)

    def all_checks(self, keys):
      return all(self.alive[k] for k in keys)

  sm = State({k: getattr(messaging.new_message(k), k) for k in watch.SERVICES})
  sm['frogpilotCarState'].vehicleState = car.CarState.new_message(canValid=True, vEgo=10.)
  sm['carControl'].latActive = True
  sm['liveLocationKalman'].inputsOK = True
  row = watch.snapshot(sm, 1_010_000_000)
  assert not row['invalid'] and row['lat'] and row['speed'] == 10.
  json.dumps(row, allow_nan=False)
  sm.alive['liveCalibration'] = False
  row = watch.snapshot(sm, 1_010_000_000)
  assert row['invalid'] == ['liveCalibration'] and 'speed' not in row
  sm.alive['liveCalibration'] = True
  sm['frogpilotCarState'].vehicleState.canValid = False
  assert watch.snapshot(sm, 1_010_000_000)['invalid'] == ['frogpilotCarState']
  sm['frogpilotCarState'].vehicleState.canValid = True
  sm.logMonoTime['frogpilotCarState'] = 750_000_000
  assert watch.snapshot(sm, 1_010_000_000)['invalid'] == ['frogpilotCarState']
