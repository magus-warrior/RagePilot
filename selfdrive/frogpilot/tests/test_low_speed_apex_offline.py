"""Offline comparisons of the Apex selector. Wheel and lane inputs are fixed."""
import pytest

from openpilot.selfdrive.controls.lib.ragepilot_camry import LaneMidpointController, LowSpeedApex
from openpilot.selfdrive.frogpilot.tests.test_apex_lanes import camry, fixture, RagePilotController


def replay(monkeypatch, speeds, *, candidate=True, offset=.15, lean=0., bend=0., interrupt=None):
  c, cs = camry.setup()
  c.LaC = RagePilotController(fixture()[0], None)
  c.starpilot_path_recovery = c.LaC.recovery
  if candidate:
    assert isinstance(c.LaC.lane, LowSpeedApex)
  else:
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
  assert not any(a for a, _, _ in run[:45])
  assert all(a for a, _, _ in run[45:])


@pytest.mark.parametrize('sign', [-1, 1])
def test_center_and_bend_independent_of_lean(monkeypatch, sign):
  for bend in (0., .0015*sign):
    result = replay(monkeypatch, [7.]*180, offset=0., lean=sign*.0008, bend=bend)
    assert result[-1][0]
    assert result[-1][1] == pytest.approx(bend, abs=1e-7)


@pytest.mark.parametrize('veto', ['brakePressed', 'steeringPressed', 'leftBlinker', 'gasPressed', 'paint', 'turn'])
def test_exit(monkeypatch, veto):
  def interrupt(i, cs, m):
    if i >= 155:
      if veto == 'paint':
        m.laneLineProbs[2] = .1
      elif veto == 'turn':
        m.action.desiredCurvature = .006
      else:
        setattr(cs, veto, True)
  result = replay(monkeypatch, [7.]*160, interrupt=interrupt)
  assert result[154][0]
  assert not any(a for a, _, _ in result[155:])


def test_short_confidence_spikes(monkeypatch):
  def interrupt(i, cs, m):
    if i//5 % 10 == 0:
      m.laneLineProbs[2] = .76
  assert not any(a for a, _, _ in replay(monkeypatch, [7.]*160, interrupt=interrupt))


def test_speed_transitions(monkeypatch):
  speeds = [4.5+.01*i for i in range(601)]
  run = replay(monkeypatch, speeds+speeds[::-1])
  assert all(a for a, _, _ in run[110:-110])
  assert not run[-1][0]
  assert max(abs(row[1]-prev[1]) for prev,row in zip(run,run[1:])) < .0001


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
