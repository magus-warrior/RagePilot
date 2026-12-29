"""Exercise the selectors through the same curvature path used by controlsd."""
from types import SimpleNamespace as NS

import pytest

from openpilot.common.params import Params, ParamKeyType
from openpilot.selfdrive.controls.lib.ragepilot_camry import (LaneMidpointController, RagePilotController,
                                                               STEERING_MODE_KEY, SteadyLaneReference, steering_mode)
from openpilot.selfdrive.frogpilot.tests.test_camry_lane_reference import lane, record, setup, tick
from openpilot.selfdrive.frogpilot.tests.test_ragepilot_camry import fixture
from openpilot.selfdrive.toad_modeld.path_recovery import PathRecovery


def setup_mode(mode):
  controls, cs = setup()
  controls.CP, _ = fixture()
  controls.LaC = RagePilotController(controls.CP, None, mode=mode)
  controls.camry_lane = controls.LaC.lane
  controls.starpilot_path_recovery = controls.LaC.recovery
  return controls, cs


@pytest.mark.parametrize('value,expected', [(None, 'apex'), (b'apex', 'apex'), (b'pulse', 'carrot'), (b'carrot', 'carrot'),
                                            (b'solo', 'solo'), (b'unknown', 'solo')])
def test_saved_mode(value, expected):
  assert steering_mode(NS(get=lambda _: value)) == expected


def test_preference_survives_manager_transition(tmp_path):
  params = Params(str(tmp_path))
  assert steering_mode(params) == 'apex'
  for mode in ('solo', 'carrot', 'apex'):
    params.put(STEERING_MODE_KEY, mode)
    params.clear_all(ParamKeyType.CLEAR_ON_MANAGER_START)
    assert steering_mode(params) == mode


@pytest.mark.parametrize('side', [-1., 1.])
def test_apex_acquires_absolute_lane_target(monkeypatch, side):
  results = []
  for model_accel in (-.10, .10):
    c, cs = setup_mode('apex')
    for i in range(220):
      m = lane(i//5, offset=side*.12, width=3.5)
      m.action.desiredCurvature = model_accel/cs.vEgo**2
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
    assert isinstance(c.camry_lane, LaneMidpointController)
    assert c.camry_lane.active and c.camry_lane.weight == 1.
    assert c.starpilot_path_recovery.status['centering_mode'] == 'apex'
    assert c.starpilot_path_recovery.status['path_recovery_version'] == PathRecovery.VERSION
    results.append(c.desired_curvature)
  assert results[0]*side > 0.
  # Under a millionth of an m/s^2 of the model's request is left at full weight.
  assert results[0] == pytest.approx(results[1], abs=1e-8)


@pytest.mark.parametrize('mode', ['solo', 'pulse'])
def test_model_only_or_existing_corrections(monkeypatch, mode):
  c, cs = setup_mode(mode)
  for i in range(100):
    m = lane(i//5, offset=.20)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
  status = c.starpilot_path_recovery.status
  assert status['centering_mode'] == mode
  assert status['path_recovery_version'] == PathRecovery.VERSION
  if mode == 'pulse':
    assert status['lane_reference_neutral_mps2'] == c.camry_lane.neutral
  else:
    assert 'lane_reference_neutral_mps2' not in status
  assert isinstance(c.camry_lane, SteadyLaneReference)
  assert c.camry_lane.active == (mode == 'pulse')
  assert (c.desired_curvature == m.action.desiredCurvature) == (mode == 'solo')


@pytest.mark.parametrize('veto', ['driver', 'signal', 'brake', 'stale', 'disagreement', 'path_bias'])
def test_apex_immediate_veto(monkeypatch, veto):
  c, cs = setup_mode('apex')
  for i in range(180):
    m = lane(i//5, offset=.12, width=3.5)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
  assert c.camry_lane.active and c.camry_lane.weight == 1.
  m = lane(36, offset=.12, width=3.5)
  if veto == 'driver':
    cs.steeringPressed = True
  elif veto == 'signal':
    cs.leftBlinker = True
  elif veto == 'brake':
    cs.brakePressed = True
  elif veto == 'disagreement':
    m.action.desiredCurvature = -.8/cs.vEgo**2
  elif veto == 'path_bias':
    m = lane(36, offset=.12, width=3.5, predicted=1.)
  selected = tick(monkeypatch, c, cs, 180, m, stale=veto == 'stale')
  assert not c.camry_lane.active and not c.camry_lane.holding
  assert selected == pytest.approx(m.action.desiredCurvature)


@pytest.mark.parametrize('side', [-1., 1.])
def test_apex_tracks_current_lines_through_a_brief_paired_dip(monkeypatch, side):
  c, cs = setup_mode('apex')
  ref = c.camry_lane
  # Matching lines hold the pair for one second after the last trusted frame.
  for i in range(240):
    m = lane(i//5, offset=side*(.17 if i < 150 else .15), width=3.5)
    m.action.desiredCurvature = -side*.054/cs.vEgo**2
    if i >= 150:
      m.laneLineProbs[1:] = [.83, .89]
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if i == 149:
      trusted = ref.trusted_at
    if i >= 150:
      assert ref.active and ref.hysteresis == 'confidence' and ref.trusted_at == trusted
      assert ref.weight == 1. and ref.runs == 1 and c.desired_curvature*side > 0.
  assert ref.offset == pytest.approx(.15*side)
  for i in range(240, 251):
    m = lane(i//5, offset=side*.15, width=3.5)
    m.laneLineProbs[1:] = [.83, .89]
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
  assert c.desired_curvature == m.action.desiredCurvature
  assert not ref.active and not ref.holding


@pytest.mark.parametrize('veto', ['acquiring', 'pulse', 'floor', 'weak', 'uncertain', 'spread', 'width', 'stale', 'disagreement'])
def test_apex_paired_dip_requires_recent_trusted_tracking(monkeypatch, veto):
  c, cs = setup_mode('pulse' if veto == 'pulse' else 'apex')
  if veto == 'floor':
    c.lane_confidence_pct = 90
  for i in range(60):
    m = lane(i//5, offset=.17, width=3.5)
    if veto == 'acquiring':
      m.laneLineProbs[1:] = [.83, .89]
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
  assert c.camry_lane.active == (veto != 'acquiring')
  m = lane(12, offset=.17, width=3.66 if veto == 'width' else 3.5)
  m.laneLineProbs[1:] = [.83, .89]
  if veto == 'weak':
    m.laneLineProbs[1:] = [.69, .69]
  elif veto == 'uncertain':
    m.laneLineStds[1:] = [.16, .16]
  elif veto == 'spread':
    edge = m.laneLines[2]
    edge.y = [y + .005*x for x, y in zip(edge.x, edge.y)]
  elif veto == 'disagreement':
    m.action.desiredCurvature = -.8/cs.vEgo**2
  tick(monkeypatch, c, cs, 60, m, stale=veto == 'stale')
  assert not c.camry_lane.active and not c.camry_lane.holding


def precise_pair(frame, side=1., width=3.15):
  m = lane(frame, offset=side*.17, width=width, k=-side*.00025)
  m.laneLineProbs[1:] = [.82, .84] if side > 0 else [.84, .82]
  m.laneLineStds[1:] = [.06, .07]
  return m


@pytest.mark.parametrize('side', [-1., 1.])
def test_apex_acquires_two_precise_lines_without_a_dominant_line(monkeypatch, side):
  c, cs = setup_mode('apex')
  cs.vEgo = 21.
  ref = c.camry_lane
  for i in range(180):
    m = precise_pair(i//5, side)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    assert ref.active == (i >= 35)
  assert ref.runs == 1 and ref.weight == 1. and ref.hysteresis is None
  assert c.starpilot_path_recovery.status['lane_reference_precise_pair']
  assert ref.offset == pytest.approx(side*.17)
  assert side*(ref.goal-ref.arc) > 0.


@pytest.mark.parametrize('veto', ['pulse', 'floor', 'weak', 'uncertain', 'wide', 'width_change', 'spread',
                                  'missing_frame', 'driver', 'feedback', 'stale', 'disagreement', 'junction', 'slow'])
def test_precise_pair_requires_full_history_and_normal_permission(monkeypatch, veto):
  c, cs = setup_mode('pulse' if veto == 'pulse' else 'apex')
  if veto == 'floor':
    c.lane_confidence_pct = 85
  for i in range(36):
    frame = i//5
    m = precise_pair(frame + int(veto == 'missing_frame' and frame >= 3))
    # One bad observation earlier in the window still prevents entry.
    if frame == 2:
      if veto == 'weak':
        m.laneLineProbs[1] = .69
      elif veto == 'uncertain':
        m.laneLineStds[2] = .11
      elif veto == 'width_change':
        m = precise_pair(frame, width=3.28)
      elif veto == 'spread':
        edge = m.laneLines[2]
        edge.y = [y+.008*x for x, y in zip(edge.x, edge.y)]
    if veto == 'wide':
      m = precise_pair(frame, width=3.7)
    if i == 35:
      if veto == 'driver':
        cs.steeringPressed = True
      elif veto == 'disagreement':
        m.action.desiredCurvature = -.9/cs.vEgo**2
      elif veto == 'junction':
        c.no_junction_until = 0.
      elif veto == 'slow':
        cs.vEgo = 9.9
    tick(monkeypatch, c, cs, i, m, stale=i == 35 and veto == 'stale', returned=int(i == 35 and veto == 'feedback'))
    record(c, i)
    assert not c.camry_lane.active and not c.camry_lane.holding


def test_precise_pair_dip_cannot_start_or_extend_tracking(monkeypatch):
  c, cs = setup_mode('apex')
  ref = c.camry_lane
  for i in range(171):
    m = precise_pair(i//5)
    if 35 <= i < 40 or i >= 65:
      m.laneLineProbs[1] = .72
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if i == 64:
      trusted = ref.trusted_at
    if i >= 65:
      assert ref.trusted_at == trusted
    if i < 155 or i >= 165:
      assert ref.active == (40 <= i < 155)
  assert ref.reason == 'confidence'
  assert not c.starpilot_path_recovery.status['lane_reference_precise_pair']


def test_precise_pair_requires_continuous_feedback_before_reentry(monkeypatch):
  c, cs = setup_mode('apex')
  for i in range(75):
    m = precise_pair(i//5)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, returned=int(i == 50))
    record(c, i)
    if i == 49:
      assert c.camry_lane.active
    if 50 <= i <= 60:
      assert not c.camry_lane.active
  assert c.camry_lane.active and c.camry_lane.runs == 2


@pytest.mark.parametrize('marking', [1, 2])
def test_apex_tracks_repeated_short_dashed_line_dips(monkeypatch, marking):
  c, cs = setup_mode('apex')
  for i in range(300):
    frame = i//5
    m = precise_pair(frame)
    # Three camera frames of lower confidence every half second.
    if frame % 10 >= 7:
      m.laneLineProbs[marking] = .72
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if i >= 50:
      assert c.camry_lane.active
  assert c.camry_lane.runs == 1 and c.camry_lane.weight == 1.
  m = precise_pair(60)
  m.laneLineProbs[marking] = .59
  tick(monkeypatch, c, cs, 300, m)
  assert not c.camry_lane.active and not c.camry_lane.holding


def test_precise_pair_recenters_in_a_shallow_bend(monkeypatch):
  from openpilot.tools import ragepilot_centering_sim as sim

  original = sim.scene

  def scene(*args, **kwargs):
    m = original(*args, **kwargs)
    m.laneLineProbs[1:3] = [.82, .84]
    m.laneLineStds[1:3] = [.06, .07]
    return m

  monkeypatch.setattr(sim, 'scene', scene)
  trace = []
  samples = sim.run(controller='apex', speed=21., preferred=.22, delay=.42, seconds=10., road=-.00035,
                    jitter=.008, wander=.008, tilt=.001, seed=2, mismatch=0., trace=trace)
  assert all(row[1] for row in trace[35:])
  assert max(abs(row[0]) for row in samples[round(6./sim.DT):]) < .05


@pytest.mark.parametrize('side', [-1., 1.])
def test_apex_holds_the_midpoint_against_a_steady_push(side):
  # The shared lane motion estimate learns the push. The earlier separate
  # integral left about 2.5 cm of mean offset in this case.
  from statistics import mean
  from openpilot.tools.ragepilot_centering_sim import DT, run
  samples = run(controller='apex', speed=20., seconds=90., preferred=side*.22, push=side*.05, tilt=.002)
  tail = [row[0] for row in samples[round(40./DT):]]
  assert abs(mean(tail)) < .025
  assert mean(value*value for value in tail)**.5 < .04


def test_apex_and_pulse_share_one_motion_estimate():
  from openpilot.selfdrive.controls.lib.ragepilot_camry import LaneMotion, SteadyLaneReference
  assert LaneMidpointController._tracking_rate is SteadyLaneReference._tracking_rate is LaneMotion._tracking_rate
  assert LaneMidpointController.RESPONSE < SteadyLaneReference.RESPONSE


@pytest.mark.parametrize('mode', ['apex', 'pulse'])
@pytest.mark.parametrize('side', [-1., 1.])
def test_both_lines_move_outward_despite_inward_heading(monkeypatch, mode, side):
  c, cs = setup_mode(mode)
  cs.vEgo = 17.
  for i in range(240):
    frame = i // 5
    # Both edges move outward at 7 cm/s. The instantaneous tangent
    # incorrectly suggests the car is already returning at 5 cm/s.
    m = lane(frame, offset=side*(.10 + .0035*frame), slope=-side*.05/cs.vEgo, width=3.1)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if i >= 100:
      assert c.camry_lane.active
    if i % 5 == 0:
      error = c.camry_lane.rate_error
    else:
      assert c.camry_lane.rate_error == error
  ref = c.camry_lane
  assert side*ref.drift < 0. < side*ref.projected_rate
  assert side*c.desired_curvature*cs.vEgo**2 > .10
  assert abs(ref.applied_push) < abs(ref.push)
  cs.steeringPressed = True
  tick(monkeypatch, c, cs, 240, lane(48, width=3.1))
  assert not ref.active
  cs.steeringPressed = False
  for i in range(241, 350):
    m = lane(i//5, offset=0., width=3.1)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if ref.active:
      break
  assert ref.active and ref.rate_error == 0.


@pytest.mark.parametrize('side', [-1., 1.])
def test_apex_opposing_arc_during_midpoint_crossing(side):
  # A 44 mph crossing and its mirror. The arc and the learned neutral
  # both predict an imminent return. The measured offset is still growing.
  ref = LaneMidpointController()
  ref.speed, ref.weight = 19.8, 1.
  ref.offset, ref.estimate = side*.1284, side*.0849
  ref.drift, ref.rate_error = -side*.017, side*.0788
  ref.feedforward, ref.neutral, ref.push = -side*.115, -side*.125, side*.026
  goal = ref._goal(-side*.0574)
  assert 0. < side*goal <= ref.LIMIT
  assert 0. < side*ref.arc_trim <= abs(ref.feedforward)
  assert ref.projected_rate*side > 0.

  # Drop the additional correction on the first uncertain frame.
  ref.hysteresis = 'confidence'
  ref._goal(-side*.0574)
  assert ref.arc_trim == 0.


@pytest.mark.parametrize('case', ['acquiring', 'small_error', 'consistent', 'opposite', 'weak', 'straight', 'aligned'])
def test_apex_requires_position_and_motion_to_dispute_the_bend(case):
  ref = LaneMidpointController()
  ref.weight, ref.speed = 1., 20.
  ref.estimate, ref.offset, ref.rate_error, ref.feedforward = .08, .14, .10, -.10
  if case == 'acquiring':
    ref.weight = .95
  elif case == 'small_error':
    ref.rate_error = .04
  elif case == 'consistent':
    ref.offset = .09
  elif case == 'opposite':
    ref.offset = .01
  elif case == 'weak':
    ref.hysteresis = 'width'
  elif case == 'straight':
    ref.feedforward = 0.
  elif case == 'aligned':
    ref.feedforward = .10
  assert ref._motion_correction(.4) == (.4*ref.rate_error, 0.)


@pytest.mark.parametrize('side', [-1., 1.])
def test_apex_crossing_does_not_hide_lane_motion(side):
  ref = LaneMidpointController()
  ref.speed, ref.weight = 19.8, 1.
  ref.offset, ref.estimate = side*.0124, side*.0726
  ref.drift, ref.rate_error = -side*.002, -side*.0953
  ref.feedforward, ref.neutral, ref.push = side*.057, side*.033, -side*.085
  goal = ref._goal(side*.016)
  assert side*ref.projected_rate < -.08
  assert side*goal < 0.
  assert ref.arc_trim == 0.


@pytest.mark.parametrize('side', [-1., 1.])
def test_apex_recovers_from_biased_tangent(monkeypatch, side):
  from openpilot.tools import ragepilot_centering_sim as sim
  scene = sim.scene

  def strength(t):
    return max(0., min(1., t-2., 11.-t))

  def biased_lines(frame, *args, **kwargs):
    model = scene(frame, *args, **kwargs)
    tilt = side*.006*strength(frame*.05)
    for line in model.laneLines[1:3]:
      line.y = [y + tilt*x for x, y in zip(line.x, line.y)]
    return model

  # Both lines agree on a shallow bend and a biased lane tangent. Test
  # measured displacement through onset, recovery and exit in both directions.
  monkeypatch.setattr(sim, 'scene', biased_lines)
  trace = []
  samples = sim.run(controller='apex', speed=20., seconds=16., preferred=-.10, jitter=0., wander=0., mismatch=0.,
                    bend=(lambda t: 0., lambda t: side*.10*strength(t)), trace=trace)
  assert all(row[1] for row in trace if row[0] >= 2.)
  assert max(abs(row[0]) for row in samples) < .33
  assert max(abs(row[0]) for row in samples[round(11./sim.DT):]) < .15


@pytest.mark.parametrize('reference', [LaneMidpointController, SteadyLaneReference])
@pytest.mark.parametrize('side', [-1., 1.])
def test_large_learned_push_releases_on_bend_exit(reference, side):
  ref = reference()
  ref.offset = ref.estimate = .24*side
  ref.drift = -.10*side
  ref.push = .15*side
  ref.neutral = .50*side
  ref.feedforward = .40*side
  goal = ref._goal(.50*side)
  assert 0. < side*goal < .40
  assert 0. < side*ref.applied_push < .025
  assert ref.push == .15*side
  ref.estimate = .02*side
  ref._goal(.50*side)
  assert ref.applied_push == ref.push


@pytest.mark.parametrize('value', [None, b'', b'broken'])
def test_unreadable_preference_does_not_request_a_live_change(value):
  assert steering_mode(NS(get=lambda _: value), startup=False) is None


def main_off(monkeypatch):
  from openpilot.selfdrive.controls import controlsd

  c, cs = setup_mode('apex')
  c.active = False
  c.camry_driver_time = 9.997
  c.sm.logMonoTime = {'carOutput': 9_996_000_000}
  c.sm['frogpilotCarState'] = NS(alwaysOnLateralEnabled=False)
  c.sm['carOutput'].actuatorsOutput.toadPilotSteerRequest = False
  cs.cruiseState = NS(available=False, enabled=False)
  cc = NS(enabled=False, latActive=False, longActive=False)
  c.requested_steering_mode = 'pulse'
  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: 10.))
  return c, cs, cc


def test_main_off_changes_once_and_keeps_torque_tune(monkeypatch):
  c, cs, cc = main_off(monkeypatch)
  lac, old_lane, old_recovery = c.LaC, c.camry_lane, c.starpilot_path_recovery
  lac.update_live_torque_params(1.8, .07, .12)
  old_lane.push = .13
  old_recovery.feedback.record(9.94, .08, True)
  for mode in ('pulse', 'solo', 'apex'):
    c.requested_steering_mode = mode
    cs.cruiseState.available = True  # Cancel with MAIN on
    c._apply_camry_steering_mode(cs, cc)
    assert lac.mode != mode and c.camry_lane is old_lane
    cs.cruiseState.available = False
    c._apply_camry_steering_mode(cs, cc)
    assert c.LaC is lac and lac.mode == mode
    assert lac.torque_params.latAccelFactor == pytest.approx(1.8)
    assert c.camry_lane is lac.lane and c.camry_lane is not old_lane
    assert c.starpilot_path_recovery is lac.recovery and lac.recovery is not old_recovery
    assert isinstance(lac.lane, LaneMidpointController if mode == 'apex' else SteadyLaneReference)
    assert lac.lane.push == 0. and lac.recovery.feedback.latest is None
    old_lane, old_recovery = lac.lane, lac.recovery
    c._apply_camry_steering_mode(cs, cc)
    assert lac.lane is old_lane and lac.recovery is old_recovery


@pytest.mark.parametrize('block', ['cruise', 'engaged', 'active', 'lateral', 'longitudinal', 'always_on',
                                   'fault', 'invalid', 'stale', 'missing', 'stale_output', 'request', 'return', 'target'])
def test_main_off_defers_until_released(monkeypatch, block):
  c, cs, cc = main_off(monkeypatch)
  output = c.sm['carOutput'].actuatorsOutput
  cs.cruiseState.enabled = block == 'cruise'
  cc.enabled, cc.latActive, cc.longActive = block == 'engaged', block == 'lateral', block == 'longitudinal'
  c.active = block == 'active'
  c.sm['frogpilotCarState'].alwaysOnLateralEnabled = block == 'always_on'
  cs.steerFaultTemporary = block == 'fault'
  cs.canValid = block != 'invalid'
  if block == 'stale':
    c.camry_driver_time = 9.9
  if block == 'missing':
    c.sm.all_checks = lambda _: False
  if block == 'stale_output':
    c.sm.logMonoTime['carOutput'] = 9_900_000_000
  output.toadPilotSteerRequest = block == 'request'
  output.steerOutputCan = 15 if block == 'return' else 0
  output.toadPilotHighTorqueTargetCan = -15 if block == 'target' else 0
  c._apply_camry_steering_mode(cs, cc)
  assert c.LaC.mode == 'apex' and c.requested_steering_mode == 'pulse'


@pytest.mark.parametrize('side', [-1., 1.])
def test_apex_rate_feedback_when_filtered_position_lags(side):
  from types import SimpleNamespace
  ref = LaneMidpointController()
  ref.speed, ref.weight, ref.active = 30., 1., True
  ref.offset, ref.estimate = side*.10, side*.04
  ref.drift, ref.rate_error = side*.09, side*.035
  ref.frames.extend((i, SimpleNamespace(confidence=.98, max_line_std=.05), 0.) for i in range(8))
  rate, trim = ref._motion_correction(0.)
  assert 0. < side*rate <= .65*abs(ref.rate_error)
  assert trim == 0.
  ref.frames[-1][1].confidence = .6
  assert ref._motion_correction(0.) == (0., 0.)
  ref.frames[-1][1].confidence = .98
  ref.drift *= -1.
  assert ref._motion_correction(0.) == (0., 0.)
