"""Offline comparisons of the Apex selector. Wheel and lane inputs are fixed."""
import pytest

from openpilot.selfdrive.controls.lib.ragepilot_camry import LaneMidpointController, LowSpeedApex
from openpilot.selfdrive.frogpilot.tests.test_apex_lanes import camry, fixture, RagePilotController


def apex(monkeypatch):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = camry.setup()
  c.LaC = RagePilotController(fixture()[0], None)
  c.camry_lane, c.starpilot_path_recovery = c.LaC.lane, c.LaC.recovery
  assert isinstance(c.camry_lane, LowSpeedApex)
  return c, cs


def replay(monkeypatch, speeds, *, candidate=True, offset=.15, lean=0., bend=0., interrupt=None):
  c, cs = apex(monkeypatch)
  if not candidate:
    c.LaC.lane = LaneMidpointController()
  c.camry_lane = lane = c.LaC.lane
  c.curvature = bend
  c.desired_curvature = bend + lean
  out = []
  for i, cs.vEgo in enumerate(speeds):
    m = camry.lane(i//5, offset, width=3.45, k=bend)
    m.action.desiredCurvature = bend + lean
    if interrupt:
      interrupt(i, cs, m)
    value = camry.tick(monkeypatch, c, cs, i, m)
    camry.record(c, i)
    c.desired_curvature = value
    out.append((lane.active, value, lane.reason))
  return out


@pytest.mark.parametrize('speed', [10., 16., 26.])
def test_existing_apex_range(monkeypatch, speed):
  assert replay(monkeypatch, [speed]*180) == replay(monkeypatch, [speed]*180, candidate=False)


def test_minimum_and_frame_count(monkeypatch):
  assert LaneMidpointController.MIN_SPEED == 10.
  assert not any(a for a, _, _ in replay(monkeypatch, [4.99]*80))
  run = replay(monkeypatch, [7.]*180)
  # Five distinct camera frames, even with five control ticks per frame.
  assert not any(a for a, _, _ in run[:20])
  assert all(a for a, _, _ in run[20:])


@pytest.mark.parametrize('sign', [-1, 1])
def test_center_and_bend_independent_of_lean(monkeypatch, sign):
  for bend in (0., .0015*sign):
    result = replay(monkeypatch, [7.]*180, offset=0., lean=sign*.0008, bend=bend)
    assert result[-1][0]
    assert result[-1][1] == pytest.approx(bend, abs=1e-7)


@pytest.mark.parametrize('veto', ['brakePressed', 'steeringPressed', 'leftBlinker', 'gasPressed', 'turn'])
def test_exit(monkeypatch, veto):
  def interrupt(i, cs, m):
    if i >= 155:
      if veto == 'turn':
        m.action.desiredCurvature = .006
      else:
        setattr(cs, veto, True)
  result = replay(monkeypatch, [7.]*160, interrupt=interrupt)
  assert result[154][0]
  assert not any(a for a, _, _ in result[155:])


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('peak,release_tick', [(.006, 61), (.008, 46), (.020, 16)])
def test_turn_ramp_releases_at_first_frame_over_limit(monkeypatch, sign, peak, release_tick):
  def turn(i, cs, m):
    if i >= 155:
      m.action.desiredCurvature = sign*peak*min(1., ((i-155)//5+1)/19.)
  result = replay(monkeypatch, [7.]*265, offset=sign*.15, interrupt=turn)
  first = 154+release_tick
  assert all(active for active, _, _ in result[154:first])
  assert result[first][2] == 'low_speed_turn'
  assert not any(active for active, _, _ in result[first:])


@pytest.mark.parametrize('sign', [-1, 1])
@pytest.mark.parametrize('source', ['model', 'wheel'])
def test_low_speed_turn_limit_is_inclusive(monkeypatch, sign, source):
  c, cs = apex(monkeypatch)
  cs.vEgo = 7.
  for i in range(161):
    m = camry.lane(i//5, sign*.15, width=3.45)
    if i >= 155:
      k = sign*(.004 if i < 160 else .00401)
      if source == 'model':
        m.action.desiredCurvature = k
      else:
        c.curvature = k
    c.desired_curvature = camry.tick(monkeypatch, c, cs, i, m)
    camry.record(c, i)
    if i >= 154:
      assert c.camry_lane.active == (i < 160)
  assert c.camry_lane.reason == 'low_speed_turn' and not c.camry_lane.holding


@pytest.mark.parametrize('side', [1, 2])
def test_single_marking_keeps_the_measured_center(monkeypatch, side):
  def fade(i, cs, m):
    if i >= 155:
      m.laneLineProbs[side] = .1
  result = replay(monkeypatch, [7.]*255, interrupt=fade)
  assert result[154][1] > 0.
  assert all(a and k == pytest.approx(result[154][1]) for a, k, _ in result[155:])


def test_short_confidence_spikes(monkeypatch):
  def interrupt(i, cs, m):
    if i//5 % 10 == 0:
      m.laneLineProbs[2] = .76
  result = replay(monkeypatch, [7.]*160, interrupt=interrupt)
  assert all(a and k > 0. for a, k, _ in result[20:])
  assert result[-1][1] == pytest.approx(replay(monkeypatch, [7.]*160)[-1][1])


@pytest.mark.parametrize('sign', [-1, 1])
def test_speed_transitions(monkeypatch, sign):
  speeds = [4.5+.01*i for i in range(601)]
  run = replay(monkeypatch, speeds+speeds[::-1], offset=sign*.15)
  assert all(a for a, _, _ in run[110:-110])
  assert not run[-1][0]
  assert max(abs(row[1]-prev[1]) for prev,row in zip(run,run[1:])) < .0001


def test_low_speed_entry_cannot_outgrow_the_last_camera_frame(monkeypatch):
  c, cs = apex(monkeypatch)
  cs.vEgo = 12.*.44704
  select = c._camry_path_curvature

  def repeat_frame(cs, m, active):
    c.sm.logMonoTime['modelV2'] = round((9.995+m.frameId*.05)*1e9)
    return select(cs, m, active)

  monkeypatch.setattr(c, '_camry_path_curvature', repeat_frame)
  weights = []
  for i in range(30):
    m = camry.lane(min(i//5, 4), offset=.15, width=3.45)
    cs.steeringPressed = i == 29
    c.desired_curvature = camry.tick(monkeypatch, c, cs, i, m)
    camry.record(c, i)
    weights.append(c.camry_lane.weight)
  assert weights[20:25] == pytest.approx([.02, .04, .06, .08, .10])
  assert weights[25:29] == pytest.approx([.10]*4)
  assert not c.camry_lane.active and not c.camry_lane.holding and weights[29] == 0.


@pytest.mark.parametrize('speed', [5.1, 5.5, 7., 9.])
@pytest.mark.parametrize('sign', [-1, 1])
def test_continuous_small_offset(monkeypatch, speed, sign):
  result = replay(monkeypatch, [speed]*170, offset=.001*sign)
  assert all(active and k*sign > 0. for active, k, _ in result[45:])


def test_softening_counts_frames_and_releases_for_a_persistent_bias():
  lane = LowSpeedApex()
  def sample(frame, offset, rate=0.):
    lane.frame, lane.offset = frame, offset
    return lane._position_gain(offset, rate)

  assert sample(0, .04) == 1.
  for frame in range(1, 7):
    gain = sample(frame, .01*(-1)**frame)
    assert all(sample(frame, .01*(-1)**frame) == gain for _ in range(4))
    assert 0. < gain < 1.
  assert lane.settled and sample(7, .04) < 1.
  assert sample(8, .06) == 1. and not lane.settled
  assert sample(9, .04) == 1.
  assert sample(10, .01, .12) == 1. and not lane.settled
  lane._reset()
  assert not lane.settled and not lane.persistent and not lane.softness
  for frame in range(12):
    gain = sample(frame, -.002)
  assert gain == 1.


def test_floor_does_not_claim_centering(monkeypatch):
  assert not any(active for active, _, _ in replay(monkeypatch, [5.]*100))


def test_low_speed_offset_tracks_motion_and_rejects_alternating_noise():
  from types import SimpleNamespace
  lane = LowSpeedApex()
  lane.speed = 5.36448
  lane.heading_speed = -.08
  for i, stamp in enumerate((0., .04, .095, .14, .20, .26, .30, .35)):
    offset = .025 + lane.heading_speed*(stamp-.30) + (-1)**i*.012
    lane.frames.append((stamp, SimpleNamespace(lane_offset=offset), 0.))
  lane.offset = .014
  assert lane._low_speed_offset() == pytest.approx(.025)
  assert lane.offset == .014
  lane.speed = 7.
  assert lane._low_speed_offset() == lane.offset
  lane._reset()
  lane.speed = 5.5
  assert lane._low_speed_offset() == lane.offset


def test_twelve_mph_speed_jitter(monkeypatch):
  # With a centered lane and a constant model lean, isolate the path
  # contribution as measured speed varies around 12 mph.
  speeds = [5.36448 + (.03 if i//5 % 2 else -.03) for i in range(230)]
  run = replay(monkeypatch, speeds, offset=0., lean=.001)
  targets = [k for active, k, _ in run[170:] if active]
  assert len(targets) == 60
  assert max(targets)-min(targets) < .00008
  assert min(targets) == pytest.approx(0., abs=1e-7)
  assert max(targets) < .00001
