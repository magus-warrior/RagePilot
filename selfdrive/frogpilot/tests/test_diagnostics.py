import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from openpilot.selfdrive.frogpilot.diagnostics import Recorder, list_trips, read_trip, finite, driving_sample, vehicle_fault_sample
from openpilot.selfdrive.frogpilot.fleetmanager import helpers
from openpilot.selfdrive.frogpilot.fleetmanager.fleet_manager import app


class Snapshot(dict):
  pass


class DiagnosticsTests(unittest.TestCase):
  def test_driving_sample_uses_current_cereal_schema_and_stale_optional_inputs(self):
    from cereal import messaging
    services = ['carState', 'carControl', 'carOutput', 'controlsState', 'modelV2',
                'longitudinalPlan', 'frogpilotPlan', 'frogpilotCarState', 'radarState']
    snapshot = Snapshot({s: getattr(messaging.new_message(s), s) for s in services})
    snapshot.alive = {s: True for s in services}
    snapshot.valid = {s: True for s in services}
    snapshot.logMonoTime = {'radarState': 9_950_000_000}
    lead = snapshot['radarState'].leadTwo
    lead.status = lead.radar = True
    lead.radarTrackId, lead.dRel, lead.aLeadK = 12, 15., -.75
    snapshot['carState'].vEgo = 10.
    snapshot['modelV2'].modelExecutionTime = .04
    snapshot['frogpilotPlan'].mapStopActive = True
    snapshot['frogpilotPlan'].mapStopState = 'armed'
    snapshot['frogpilotPlan'].mapStopDistance = 13.
    snapshot['frogpilotPlan'].vCruise = 6.
    snapshot['controlsState'].personality = 'aggressive'
    snapshot['frogpilotPlan'].desiredFollowDistance = 16
    snapshot['frogpilotPlan'].maxAcceleration = .75
    snapshot['frogpilotCarState'].trafficMode = True
    sample = driving_sample(snapshot, 10.)
    self.assertEqual(sample['speed'], 10.)
    self.assertEqual((sample['personality'], sample['base_follow_m'], sample['accel_limit']), ('aggressive', 16, .75))
    snapshot['controlsState'].personality = 'standard'
    self.assertEqual(driving_sample(snapshot, 10.)['personality'], 'standard')
    self.assertEqual(sample['radar_leads'][0]['slot'], 1)
    self.assertEqual(sample['radar_leads'][0]['gap'], 15.)
    self.assertEqual(sample['radar_leads'][0]['accel'], -.75)
    self.assertIsNone(driving_sample(snapshot, 10.3)['radar_leads'])
    self.assertAlmostEqual(sample['model_ms'], 40., places=4)
    self.assertTrue(sample['traffic_mode'])
    self.assertTrue(sample['map_stop_active'])
    self.assertEqual(sample['map_stop_state'], 'armed')
    self.assertEqual(sample['map_stop_distance_m'], 13.)
    self.assertEqual(sample['planned_cruise_speed_mps'], 6.)
    snapshot.alive['frogpilotCarState'] = False
    snapshot.alive['frogpilotPlan'] = False
    self.assertIsNone(driving_sample(snapshot, 11.)['base_follow_m'])
    self.assertIsNone(driving_sample(snapshot, 11.)['accel_limit'])
    self.assertIsNone(driving_sample(snapshot, 11.)['traffic_mode'])
    self.assertIsNone(driving_sample(snapshot, 11.)['map_stop_active'])

  def test_path_evidence_and_heartbeat_age(self):
    from types import SimpleNamespace as NS
    from openpilot.selfdrive.frogpilot.diagnostics import path_evidence, recovery_snapshot
    def line(y):
      return NS(x=[0., 30.], y=[y, y])
    model = NS(laneLineProbs=[0., .98, .96, 0.], laneLineStds=[0., .1, .1, 0.],
               laneLines=[None, line(-1.5), line(2.), None], position=line(.05))
    sm = Snapshot(modelV2=model)
    sm.logMonoTime = {'modelV2': 10_000_000_000}
    sm.valid = sm.alive = {'modelV2': True}
    self.assertEqual(path_evidence(sm, 10.05, 20.), dict(geometry='valid', left_of_center_m=.29,
                     path_left_of_center_m=.2, lookahead_m=16.))
    model.laneLineProbs[2] = .11
    self.assertEqual(path_evidence(sm, 10.05, 20.), dict(geometry='weak_lines'))
    self.assertIsNone(path_evidence(sm, 10.3, 20.))
    status = dict(published_at_unix=100., path_recovery_state='gated', path_recovery_confirmed=False,
                  path_recovery_curvature_delta=0.)
    params = {'ToadPilotSteeringStatus': json.dumps(status)}
    self.assertEqual(recovery_snapshot(params, 100.5)['age_s'], .5)
    self.assertIsNone(recovery_snapshot(params, 100.5)['gate'])
    self.assertIsNone(recovery_snapshot(params, 100.5)['last_reset'])
    status['centering_last_reset'] = dict(count=8, mono=25., reason='steering_feedback', measured_s=.95, paired=False, limited=True)
    status.update(path_recovery_version=21, centering_mode='hold', centering_lat_accel=.05, centering_stored_lat_accel=.04,
                  centering_filtered_offset_m=.11, centering_at_limit=False)
    status.update(path_recovery_gate='lane_offset', centering_evidence_frames=0, visible_line_check='edge_margin', one_line_request_ticks=9, two_line_request_ticks=21, strong_lane_early_ticks=5,
                  retained_lane_ticks=4,
                  wide_lane_side='right', wide_lane_source='tug', wide_lane_opening=False, wide_lane_target_left_m=-.30,
                  wide_lane_min_gap_m=1.545, wide_lane_request_ticks=7, wide_lane_frames=13,
                  wide_lane_baseline_m=3.09, wide_lane_baseline_age_s=2., wide_lane_min_width_m=4.05,
                  wide_lane_max_width_m=4.15, wide_lane_prompt_only=True, centering_junction_remaining_s=.7,
                  wide_lane_blocked_by=None, midpoint_city_bend_ticks=8)
    params['ToadPilotSteeringStatus'] = json.dumps(status)
    snapshot = recovery_snapshot(params, 100.5)
    self.assertEqual((snapshot['gate'], snapshot['early_frames']), ('lane_offset', 0))
    self.assertEqual((snapshot['wide_prompt_only'], snapshot['junction_clear_s']), (True, .7))
    self.assertEqual(snapshot['last_reset'], status['centering_last_reset'])
    self.assertEqual((snapshot['mode'], snapshot['version']), ('hold', 21))
    self.assertEqual(tuple(snapshot[k] for k in ('lat_accel', 'stored_lat_accel', 'filtered_offset_m', 'at_limit')), (.05, .04, .11, False))
    self.assertEqual(snapshot['strong_early_ticks'], 5)
    self.assertEqual(snapshot['retained_ticks'], 4)
    self.assertEqual((snapshot['line_check'], snapshot['one_line_ticks'], snapshot['two_line_ticks']), ('edge_margin', 9, 21))
    self.assertEqual(tuple(snapshot[k] for k in ('wide_side','wide_source','wide_opening','wide_target_left_m','wide_min_gap_m','wide_ticks')),
                     ('right','tug',False,-.30,1.545,7))
    self.assertEqual(tuple(snapshot[k] for k in ('wide_baseline_m', 'wide_baseline_age_s', 'wide_min_width_m',
                                                 'wide_max_width_m', 'wide_frames', 'wide_blocked_by', 'city_bend_ticks')),
                     (3.09, 2., 4.05, 4.15, 13, None, 8))
    self.assertIsNone(recovery_snapshot(params, 102.))
    self.assertIsNone(recovery_snapshot(params, 99.))
    self.assertIsNone(recovery_snapshot({'ToadPilotSteeringStatus': b'{'}, 101.))

  def test_lane_position_preserves_signed_distances_and_model_confidence(self):
    from cereal import messaging
    from openpilot.selfdrive.frogpilot.diagnostics import lane_position
    model = messaging.new_message('modelV2').modelV2
    self.assertIsNone(lane_position(model))
    lines = model.init('laneLines', 4)
    lines[1].x, lines[1].y = [0.], [-1.4]
    lines[2].x, lines[2].y = [0.], [1.8]
    model.laneLineProbs = [0., .99, .94, 0.]
    self.assertEqual(lane_position(model), dict(left_y_m=-1.4, right_y_m=1.8,
                                                left_prob=.99, right_prob=.94,
                                                left_of_center_m=.2, lane_change='off'))
    lines[2].x = [2.]
    self.assertIsNone(lane_position(model))

  def test_vehicle_fault_records_invalid_can_and_panda_health(self):
    from cereal import messaging
    controls = messaging.new_message('controlsState').controlsState
    controls.alertType = 'canBusMissing/immediateDisable'
    car = messaging.new_message('carState').carState
    car.canTimeout = True
    car.canErrorCounter = 3
    pandas = messaging.new_message('pandaStates', 1).pandaStates
    pandas[0].canState0.totalErrorCnt = 14
    snapshot = Snapshot(controlsState=controls, carState=car, pandaStates=pandas)
    snapshot.alive = dict.fromkeys(snapshot, True)
    snapshot.valid = dict(controlsState=False, carState=False, pandaStates=True)

    with tempfile.TemporaryDirectory() as directory:
      recorder = Recorder(directory)
      recorder.start('test-model')
      recorder.fault(vehicle_fault_sample(snapshot, 1.))
      fault = json.loads(recorder.path.read_text().splitlines()[-1])
      recorder.close()
    self.assertEqual(fault['type'], 'vehicle_fault')
    self.assertEqual(fault['alert_type'], 'canBusMissing/immediateDisable')
    self.assertFalse(fault['car']['can_valid'])
    self.assertTrue(fault['car']['can_timeout'])
    self.assertEqual(fault['car']['can_error_counter'], 3)
    self.assertEqual(fault['pandas'][0]['can_buses'][0]['errors'], 14)

  def test_rotation_pruning_and_complete_summaries(self):
    with tempfile.TemporaryDirectory() as directory:
      recorder = Recorder(directory, segment_limit=2048, total_limit=24000, max_segments=3)
      recorder.start('test-model')
      for i in range(200):
        recorder.sample(dict(mono=i * .2, steering_pressed=i % 7 == 0,
                             requested_steer=1., output_steer=.8, model_ms=35., speed=10.))
      recorder.close()
      traces = list(Path(directory).glob('*.jsonl'))
      self.assertLessEqual(len(traces), 3)
      self.assertLessEqual(sum(p.stat().st_size for p in Path(directory).iterdir()), 24000)
      summaries = list_trips(directory)
      self.assertTrue(summaries)
      self.assertTrue(all(s['complete'] and s['samples'] > 0 for s in summaries))
      self.assertTrue(all(s['peak_model_ms'] == 35 for s in summaries))
      result = read_trip(summaries[0]['id'], directory)
      self.assertTrue(result['samples'])

  def test_override_events_count_edges_and_same_second_sessions_do_not_overwrite(self):
    with tempfile.TemporaryDirectory() as directory:
      recorder = Recorder(directory)
      recorder.start('test-model')
      first = recorder.session
      for state in [False, True, True, False, True]:
        recorder.sample(dict(mono=1., steering_pressed=state))
      recorder.close()
      self.assertEqual(recorder.summary['override_events'], 2)
      recorder.start('test-model')
      self.assertNotEqual(recorder.session, first)
      recorder.close()
      self.assertEqual(len(list(Path(directory).glob('*.jsonl'))), 2)

  def test_prune_uses_file_age_when_the_newest_drive_started_before_clock_sync(self):
    with tempfile.TemporaryDirectory() as directory:
      root = Path(directory)
      older = root / '20261205T110000Z-12345678-001.jsonl'
      recent = root / '20231121T211045Z-abcdef01-004.jsonl'
      older.write_text('{}\n')
      recent.write_text('{}\n')
      os.utime(older, (1000, 1000))
      os.utime(recent, (2000, 2000))

      Recorder(root, max_segments=1)

      self.assertFalse(older.exists())
      self.assertTrue(recent.exists())

  def test_trace_reader_rejects_traversal_and_symlinks(self):
    with tempfile.TemporaryDirectory() as directory:
      with self.assertRaises(ValueError):
        read_trip('../private', directory)
      name = '20261105T000000Z-deadbeef-001'
      target = Path(directory) / 'other'
      target.write_text('{}')
      (Path(directory) / (name + '.jsonl')).symlink_to(target)
      with self.assertRaises(ValueError):
        read_trip(name, directory)

  def test_browser_response_is_bounded_and_nonfinite_values_are_null(self):
    with tempfile.TemporaryDirectory() as directory:
      recorder = Recorder(directory)
      recorder.start('test-model')
      for i in range(2200):
        recorder.sample(dict(mono=i * .2, speed=finite(float('nan'))))
      recorder.close()
      response = read_trip(recorder.summary['id'], directory)
      self.assertLessEqual(len(response['samples']), 1000)
      self.assertIsNone(response['samples'][0]['speed'])

  def test_model_changes_require_confirmed_offroad_and_installed_runtime(self):
    with patch.object(helpers, '_require_toadpilot_offroad', side_effect=ValueError('onroad')), \
         patch.object(helpers.params, 'put') as put:
      with self.assertRaises(ValueError):
        helpers.set_toadpilot_model({'model': 'toad-south-carolina'})
      put.assert_not_called()
    with patch.object(helpers, '_require_toadpilot_offroad'), \
         patch.object(helpers, 'get_toadpilot_models', return_value={'models': [dict(id='missing', installed=False)]}):
      with self.assertRaises(ValueError):
        helpers.set_toadpilot_model({'model': 'missing'})

  def test_http_health_reports_stale_and_download_rejects_invalid_id(self):
    client = app.test_client()
    with patch.object(helpers.params_memory, 'get', return_value=json.dumps({'published_at_unix': 1}).encode()):
      response = client.get('/toadpilot/health')
      self.assertEqual(response.status_code, 200)
      self.assertFalse(response.json['fresh'])
      self.assertEqual(response.headers['Cache-Control'], 'no-store')
    self.assertEqual(client.get('/toadpilot/trips/invalid/download').status_code, 404)
    self.assertEqual(client.get('/diagnostics').status_code, 200)
    self.assertEqual(client.post('/toadpilot/models', json={'model': 'unknown', 'extra': True}).status_code, 400)


if __name__ == '__main__':
  unittest.main()


def test_heading_evidence_keeps_pose_distinct_and_rejects_stale_inputs():
  from cereal import messaging
  from openpilot.selfdrive.frogpilot.diagnostics import heading_evidence

  sm = Snapshot({s: getattr(messaging.new_message(s), s) for s in ('modelV2', 'liveLocationKalman')})
  sm.alive = sm.valid = {s: True for s in sm}
  sm.logMonoTime = {s: 10_000_000_000 for s in sm}
  m, loc = sm['modelV2'], sm['liveLocationKalman']
  m.frameId = 123
  m.position.x, m.position.y = [0., .3], [0., .0015]
  m.velocity.x, m.velocity.y = [30.], [.15]
  m.orientationRate.z = [-.009]
  m.orientation.z, m.orientation.t = [0.]*9+[-.01], [0.]*9+[.79]
  loc.inputsOK = loc.sensorsOK = loc.posenetOK = loc.deviceStable = True
  for v in (loc.angularVelocityCalibrated, loc.velocityCalibrated):
    v.valid = True
    v.value, v.std = [0., -.12, -.008], [.01, .04, .001]
  h = heading_evidence(sm, 10.02, 30.)
  assert h['frame'] == 123 and h['path_angle_rad'] == .005 and h['horizon_s'] == .79
  assert h['model_yaw_rad'] == -.01 and h['model_yaw_rate'] == -.009
  assert h['vy'] == -.12 and h['model_vy'] == .15
  assert h['yaw_rate'] == -.008 and h['yaw_rate_std'] == .001
  loc.posenetOK = False
  assert 'vy' not in heading_evidence(sm, 10.02, 30.)
  loc.posenetOK = True
  sm.logMonoTime['liveLocationKalman'] -= 200_000_000
  assert 'yaw_rate' not in heading_evidence(sm, 10.02, 30.)
  assert heading_evidence(sm, 10.2, 30.) is None
  assert heading_evidence(sm, 10.02, 0.) is None
  m.position.x = [0., 0.]
  assert heading_evidence(sm, 10.02, 30.) is None
