import json

import pytest
from cereal import log, messaging

from openpilot.selfdrive.frogpilot.diagnostics import Recorder, driving_sample, lane_change_evidence


class Snapshot(dict):
  pass


@pytest.fixture
def sm():
  services = ['carState', 'carControl', 'carOutput', 'controlsState', 'modelV2',
              'longitudinalPlan', 'frogpilotPlan', 'frogpilotCarState', 'radarState']
  snapshot = Snapshot({s: getattr(messaging.new_message(s), s) for s in services})
  snapshot.alive = dict.fromkeys(services, True)
  snapshot.valid = dict.fromkeys(services, True)
  snapshot.logMonoTime = {'modelV2': 10_000_000_000}
  model = snapshot['modelV2']
  model.frameId = 5157
  model.meta.laneChangeState = 'laneChangeStarting'
  model.meta.laneChangeDirection = 'left'
  probs = [0.] * 8
  probs[log.Desire.laneChangeLeft] = .015
  probs[log.Desire.laneChangeRight] = .006
  model.meta.desireState = probs
  model.meta.desirePrediction = probs * 4
  model.position.x, model.position.y = [0., 20., 40.], [0., .1, .4]
  model.orientation.t, model.orientation.z = [0., .5, 1.5], [0., .02, .1]
  model.orientationRate.z = [.03]
  for line, y in zip(model.init('laneLines', 4), [-4., -1., 2., 5.]):
    line.x, line.y = [0., 40.], [y, y + .4]
  model.laneLineProbs = [.2, .91, .06, .3]
  model.laneLineStds = [.4, .2, .7, .4]
  return snapshot


def test_maneuver_on_disk(sm, tmp_path):
  sample = driving_sample(sm, 10.05)
  recorder = Recorder(tmp_path)
  recorder.start('example')
  recorder.sample(sample)
  recorder.close()
  data = json.loads(recorder.path.read_text().splitlines()[1])['lane_change']
  assert data['frame'] == 5157 and data['model_ns'] == 10_000_000_000
  assert data['direction'] == 'left' and data['state'] == 'laneChangeStarting'
  assert not data['below_finish_threshold']
  assert data['predicted_left'] == [.015] * 4
  assert data['predicted_right'] == [.006] * 4
  assert data['line_prob'] == [.2, .91, .06, .3]
  assert data['line_y_m'][1] == [-1., -.9, -.8, -.7, -.6]
  assert data['path_y_m'] == [.05, .1, .25, .4]
  assert data['yaw_plan'] == [[0., 0.], [.5, .02]]
  assert data['yaw_rate_rad_s'] == .03


def test_finishing_with_no_blinker_or_current_lines(sm):
  model = sm['modelV2']
  model.meta.laneChangeDirection = 'right'
  model.meta.laneChangeState = 'laneChangeFinishing'
  model.meta.desireState = [0.] * 8
  model.init('laneLines', 0)
  sample = driving_sample(sm, 10.1)
  assert sample['lane'] is None
  data = sample['lane_change']
  assert data['direction'] == 'right' and data['below_finish_threshold']
  assert data['line_y_m'] == []


def test_partial_and_invalid_geometry(sm):
  model = sm['modelV2']
  model.meta.desireState = []
  model.meta.desirePrediction = []
  model.laneLines[2].y = [1., float('nan')]
  model.position.x, model.position.y = [0., 14.], [0., .7]
  data = lane_change_evidence(sm, 10.05)
  assert data['path_x_m'] == [10.] and data['path_y_m'] == [.5]
  assert data['line_y_m'][2] is None
  assert 'below_finish_threshold' not in data and 'predicted_left' not in data
  json.dumps(data, allow_nan=False)


def test_skip_off_stale_future_and_invalid(sm):
  assert lane_change_evidence(sm, 10.2) is None
  assert lane_change_evidence(sm, 9.99) is None
  sm.valid['modelV2'] = False
  assert lane_change_evidence(sm, 10.05) is None
  sm.valid['modelV2'] = True
  sm['modelV2'].meta.laneChangeState = 'off'
  assert 'lane_change' not in driving_sample(sm, 10.05)
