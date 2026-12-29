"""Exercise the selectable observer through the Camry curvature selector."""
from math import isfinite

import pytest

from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


def acquire(monkeypatch, *, speed=30., curve=0., bow=0., setting='smooth', offset=0., count=45):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', setting)
  c, cs = setup_mode('apex')
  cs.vEgo = speed
  c.curvature = c.desired_curvature = curve
  for i in range(count):
    m = lane(i//5, offset, k=curve, width=3.45)
    m.action.desiredCurvature = curve
    for line in m.laneLines[1:3]:
      line.y = [y - bow*x*max(0., 10.-x)/25. for x, y in zip(line.x, line.y)]
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
  assert c.camry_lane.active
  return c, cs


@pytest.mark.parametrize('side', [-1., 1.])
def test_near_bow_does_not_set_the_holding_turn(monkeypatch, side):
  # The lines bow by just 1 mm over the first ten metres. The car and
  # the road are straight. A ten-metre fit alone reports about 0.07 m/s².
  c, _ = acquire(monkeypatch, bow=side*.001, count=36)
  ref = c.camry_lane
  assert abs(ref.near_arc) > .05
  assert abs(ref.neutral) < .03
  assert abs(ref.feedforward) < .03


@pytest.mark.parametrize('curve', [-.0006, .0003, .0008])
def test_bend_and_torque_reference_survive_the_long_fit(monkeypatch, curve):
  c, _ = acquire(monkeypatch, curve=curve)
  ref = c.camry_lane
  assert ref.neutral == pytest.approx(curve*900., abs=.005)
  assert ref._hold_arc() == ref.near_arc
  assert abs(ref.goal) <= ref.CEILING


def test_correct_once_per_camera_frame(monkeypatch):
  c, cs = acquire(monkeypatch, offset=.12, count=41)
  ref = c.camry_lane
  cov = ref.observer.covariance.copy()
  for i in range(41, 46):
    m = lane(i//5, offset=.12, width=3.45)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    assert ref.active
    assert (ref.observer.covariance == cov).all() == (i < 45)
    assert all(map(isfinite, ref.observer.state))
  assert len(ref.observer.arcs) == 3


@pytest.mark.parametrize('veto', ['steeringPressed', 'brakePressed', 'leftBlinker', 'canValid', 'steerFaultTemporary', 'stale'])
def test_veto_ends_projection_immediately(monkeypatch, veto):
  c, cs = acquire(monkeypatch, offset=.12, count=160)
  ref = c.camry_lane
  assert ref.observer.commands
  if veto != 'stale':
    setattr(cs, veto, veto != 'canValid')
  m = lane(32, offset=.12, width=3.45)
  tick(monkeypatch, c, cs, 160, m, stale=veto == 'stale')
  assert not ref.active and not ref.holding
  assert not ref.observer.commands and not ref.observer.arcs


def test_setting_is_latched_and_unknown_values_use_v67(monkeypatch):
  c, _ = acquire(monkeypatch, setting='unknown', bow=.001)
  assert c.camry_lane.observer is None
  assert abs(c.camry_lane.neutral) > .05
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'smooth')
  assert c.camry_lane.observer is None
  for mode in ('solo', 'pulse'):
    other, _ = setup_mode(mode)
    assert other.camry_lane.observer is None


@pytest.mark.parametrize('speed', [5.5, 10., 17.])
def test_short_fit_retains_v67(monkeypatch, speed):
  a, _ = acquire(monkeypatch, speed=speed, offset=.1, count=160)
  b, _ = acquire(monkeypatch, speed=speed, offset=.1, count=160, setting='v67')
  assert a.desired_curvature == b.desired_curvature
  assert a.camry_lane.observer_share == 0.


def test_road_span_changes_without_an_apex_exit(monkeypatch):
  c, cs = acquire(monkeypatch, speed=18., offset=.10, count=160)
  ref = c.camry_lane
  shares = []
  for i in range(160, 961):
    cs.vEgo = 26.-abs(i-560)*.02
    m = lane(i//5, offset=.10, width=3.45)
    prior = c.desired_curvature
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    assert ref.active and ref.runs == 1 and ref.weight == 1.
    assert abs(c.desired_curvature-prior)*cs.vEgo**2 <= .05001
    shares.append(ref.observer_share)
  assert shares[0] == shares[-1] == 0. and max(shares) == 1.
  assert max(abs(a-b) for a, b in zip(shares, shares[1:])) < .005
