"""The smoothed Camry lane reference against the earlier frame-by-frame one.

These run the closed-loop curvature benchmark. It has no torque or rack model.
"""
from math import sqrt
from statistics import mean
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.ragepilot_camry import DriftLaneReference, SteadyLaneReference
from openpilot.tools.ragepilot_centering_sim import DT, run

SETTLE = round(20. / DT)


def reversals(samples, size=.06):
  """Count swings of the whole lateral request larger than size, per minute."""
  request = [s[2] for s in samples[SETTLE:]]
  high = low = request[0]
  heading = count = 0
  for value in request:
    high, low = max(high, value), min(low, value)
    if heading >= 0 and high-value > size:
      heading, count, high, low = -1, count+1, value, value
    elif heading <= 0 and value-low > size:
      heading, count, high, low = 1, count+1, value, value
  return count / (len(request)*DT/60.)


def rms(samples):
  return sqrt(mean(s[0]**2 for s in samples[SETTLE:]))


@pytest.mark.parametrize('speed', [12., 20., 24.])
def test_far_fewer_reversals_without_looser_centering(speed):
  noisy = dict(speed=speed, seconds=80., tilt=.002)
  before, after = run(controller='v59', **noisy), run(controller='current', **noisy)
  assert reversals(after) < .3 * reversals(before)
  assert rms(after) < rms(before) < .06


@pytest.mark.parametrize('delay', [.1, .25, .5])
def test_settles_without_oscillation_on_clean_lines(delay):
  samples = run(controller='current', speed=20., seconds=40., delay=delay, jitter=0., wander=0., mismatch=0.)
  assert max(abs(s[0]) for s in samples[SETTLE:]) < .005
  assert reversals(samples, .01) == 0.
  # One approach. It may not swing past the midpoint by more than 2 cm.
  assert min(s[0] for s in samples) > -.02


@pytest.mark.parametrize('side', [-1., 1.])
def test_mirrored_model_preference_and_push(side):
  samples = run(controller='current', speed=20., seconds=90., preferred=side*.22, push=side*.05, tilt=.002)
  late = [s[0] for s in samples[round(50. / DT):]]
  assert abs(mean(late)) < .025


def test_learns_a_steady_push_that_the_earlier_reference_leaves():
  kwargs = dict(speed=20., seconds=90., push=.05, tilt=.002)
  late = lambda samples: mean(s[0] for s in samples[round(50. / DT):])
  assert late(run(controller='v59', **kwargs)) > .04
  assert abs(late(run(controller='current', **kwargs))) < .025


def test_holds_the_midpoint_at_highway_speed():
  samples = run(controller='current', speed=30., seconds=80., tilt=.002)
  assert rms(samples) < .05
  assert mean(abs(s[0]) <= .05 for s in samples[SETTLE:]) > .75


def test_driver_and_signal_still_end_it_at_once():
  events = (('driver', 30., 34.), ('blinker', 45., 51.))
  samples = run(controller='current', speed=20., seconds=60., events=events, jitter=0., wander=0., mismatch=0.)
  # With the driver or a signal the request is the model's alone.
  for start, end in ((30.1, 34.), (45.1, 51.)):
    assert all(s[1] == 0. for s in samples[round(start / DT):round(end / DT)])


def chosen(monkeypatch, reason, *, ready=True, active=False):
  """Run one tick with the parent classes' verdict fixed."""
  def parent(self, model, speed, stamp, now, recovery, **kwargs):
    self.ready, self.active, self.reason = ready, active, reason
    return 'lane target' if active else 'fallback'
  monkeypatch.setattr(DriftLaneReference, 'choose', parent)
  return parent


def tick(lane, now, previous=.0004):
  return lane.choose(None, 20., now, now, NS(status={}), previous=previous, measured=0.)


def test_keeps_the_turn_through_a_brief_unmatched_return(monkeypatch):
  lane = SteadyLaneReference()
  chosen(monkeypatch, 'lane', active=True)
  assert tick(lane, 10.00) == 'lane target' and not lane.holding
  chosen(monkeypatch, 'release_miss')
  assert tick(lane, 10.01) == .0004 and lane.holding
  assert tick(lane, 10.29) == .0004
  # No longer than the limit, and no second hold without a fresh lane tick.
  assert tick(lane, 10.32) == 'fallback' and not lane.holding
  assert tick(lane, 10.33) == 'fallback'


@pytest.mark.parametrize('reason', sorted(SteadyLaneReference.CAMERA))
def test_camera_doubt_hands_back_on_the_same_tick(monkeypatch, reason):
  lane = SteadyLaneReference()
  chosen(monkeypatch, 'lane', active=True)
  tick(lane, 10.00)
  chosen(monkeypatch, reason)
  assert tick(lane, 10.01) == 'fallback' and not lane.holding


def test_driver_or_signal_hands_back_on_the_same_tick(monkeypatch):
  lane = SteadyLaneReference()
  chosen(monkeypatch, 'lane', active=True)
  tick(lane, 10.00)
  chosen(monkeypatch, 'excluded', ready=False)
  assert tick(lane, 10.01) == 'fallback' and not lane.holding
  chosen(monkeypatch, 'release_miss')
  assert tick(lane, 10.02) == 'fallback'


def test_does_not_hold_a_nonfinite_turn(monkeypatch):
  lane = SteadyLaneReference()
  chosen(monkeypatch, 'lane', active=True)
  tick(lane, 10.00)
  chosen(monkeypatch, 'release_miss')
  assert tick(lane, 10.01, previous=float('nan')) == 'fallback'
