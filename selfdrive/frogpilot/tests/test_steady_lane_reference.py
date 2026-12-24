"""The smoothed Camry lane reference against the earlier frame-by-frame one.

These run the closed-loop curvature benchmark. It has no torque or rack model.
"""
from math import sqrt
from statistics import mean
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.ragepilot_camry import DriftLaneReference, SteadyLaneReference
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery
from openpilot.tools.ragepilot_centering_sim import DT, run, scene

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


def bend(size, late=0.):
  """Lateral acceleration of a bend from 40 to 48 s, easing over 1.5 s."""
  return lambda t: size*max(0., min(1., (t-late-40.)/1.5, (48.-t+late)/1.5))


def worst(samples):
  return max(abs(s[0]) for s in samples[round(40. / DT):round(60. / DT)])


@pytest.mark.parametrize('speed', [12., 20., 30.])
def test_a_misread_road_arc_is_not_taken_for_sideways_motion(speed):
  # The road is straight and the camera reads a gentle bend for eight seconds.
  samples = run(controller='current', speed=speed, seconds=70., tilt=.002, bend=(bend(0.), bend(.10)))
  assert worst(samples) < .26
  assert mean(abs(s[0]) for s in samples[round(48. / DT):round(60. / DT)]) < .13


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('read, late', [(1., 0.), (.85, 0.), (1.15, 0.), (1., .2)])
def test_follows_a_bend_read_well_or_poorly(side, read, late):
  road = bend(side*.4)
  samples = run(controller='current', speed=20., seconds=70., tilt=.002, bend=(road, bend(side*.4*read, late)))
  assert worst(samples) < .26
  assert rms(samples[round(35. / DT):]) < .12


@pytest.mark.parametrize('controller', ['pulse', 'apex'])
@pytest.mark.parametrize('side', [-1., 1.])
def test_keeps_room_to_correct_in_a_firm_bend(controller, side):
  # At 0.8 m/s² a ceiling equal to the accepted road arc left 0.05 m/s² of
  # correction and the car slid 45 to 55 cm to the outside.
  road = bend(side*.8)
  samples = run(controller=controller, speed=27., seconds=70., tilt=.002, bend=(road, road), preview=True)
  assert worst(samples) < .40
  assert max(abs(row[2]) for row in samples) <= 1.2


def test_near_arc_moves_the_neutral_turn_only_by_its_change():
  lane = SteadyLaneReference()
  lane.frames, lane.speed = [(0., NS(lane_offset=0., lane_slope=0., lane_curvature=0.), 0.)], 20.
  lane.offset = lane.arc = 0.
  for i in range(1500):
    lane.tick_now, lane.stamp, lane.wheel = 10.+i*DT, 10.+(i//5)*.05, 0.
    lane.arc = .10 if i >= 100 else 0.
    lane.frames = [(lane.stamp, NS(lane_offset=0., lane_slope=0., lane_curvature=lane.arc/lane.speed**2), lane.arc/lane.speed**2)]
    lane._tracking_rate(0., 0.)
    if i == 100:
      assert lane.neutral == pytest.approx(.10, abs=.001)
  # The car held the midpoint with a straight wheel, so the reading was wrong.
  assert abs(lane.neutral) < .02 and abs(lane.estimate) < .02
  assert lane.push == pytest.approx(-.10, abs=.02)



@pytest.mark.parametrize('side', [-1., 1.])
def test_upcoming_bend_changes_the_target_without_inventing_drift(side):
  lane = SteadyLaneReference()
  lane.speed = 20.
  lane.offset = lane.arc = 0.
  for i in range(100):
    lane.tick_now, lane.stamp, lane.wheel = 10.+i*DT, 10.+(i//5)*.05, 0.
    lane.frames = [(lane.stamp, NS(lane_offset=0., lane_slope=0., lane_curvature=0.), 0.)]
    lane.arc = side*.30 if i >= 10 else 0.
    lane._tracking_rate(0., 0.)
  assert lane.neutral == pytest.approx(0.)
  assert lane.estimate == pytest.approx(0.)
  assert lane.drift == pytest.approx(0.)
  assert lane.push == pytest.approx(0.)
  assert lane._goal(0.) == pytest.approx(side*.30*lane.PREVIEW_SHARE)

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
  feedback = NS(checked_at=now, fresh_return=True, can_keep_observation=True, blocked_by='release_miss')
  return lane.choose(None, 20., now, now, NS(status={}, feedback=feedback), previous=previous, measured=0.)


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


@pytest.mark.parametrize('reason', ['repeated_frame', 'uncertain', 'geometry', 'preview', 'confirming', 'width',
                                    'confidence', 'precision', 'bend', 'excluded', 'initial'])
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


@pytest.mark.parametrize('loss', ['no_request', 'inconsistent', 'repeated', 'miss_with_invalid_packet', 'large_error'])
def test_hold_requires_current_coherent_feedback(loss):
  lane, recovery = SteadyLaneReference(), ModelPathRecovery()
  feedback = recovery.feedback

  def step(i, problem=None):
    now, stamp = 10. + i * DT, 10. + (i // 5) * .05
    model = scene(i // 5, .12, 0., 0., 3.5, 45., 0.)
    model.action = NS(desiredCurvature=0.)
    packet = NS(steer=0., steerOutputCan=0, toadPilotHighTorqueTargetCan=25 if problem else 0,
                toadPilotSteerRequest=problem not in ('no_request', 'miss_with_invalid_packet'))
    if problem == 'inconsistent':
      packet.steer = .1
    if problem == 'large_error':
      packet.toadPilotHighTorqueTargetCan = 100
    if problem == 'miss_with_invalid_packet':
      feedback.pending_lane = feedback.older
    returned_at = feedback.output_time if problem == 'repeated' else now - .004
    blocked, paired, _ = feedback.check(packet, returned_at, now, True, False)
    value = lane.choose(model, 27., stamp, now, recovery, ready=True, paired=paired, blocked=blocked,
                        previous=.0001, measured=0., fallback=0.)
    feedback.record(now, 0., True)
    return value

  for i in range(50):
    step(i)
  assert lane.active
  assert step(50, 'mismatch') == .0001 and lane.holding
  assert step(51, loss) == 0. and not lane.holding
  assert not recovery.status['lane_reference_holding']
  # A new mismatch cannot revive a cancelled hold.
  assert step(52, 'mismatch') == 0. and not lane.holding
