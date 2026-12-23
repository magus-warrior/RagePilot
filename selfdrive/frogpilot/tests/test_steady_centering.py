"""Centering version 21: one continuous trim in place of confirmed bursts."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery, PathRecovery, SteadyCentering

DT = .01
SPEED = 25.


def drive(law, seconds, mode='measure', start=0., error=.20, drift=0., speed=SPEED, cap=SteadyCentering.MAX_LAT_ACCEL):
  out = []
  for n in range(round(seconds / DT)):
    t = start + n * DT
    frame = int(round(t / .05 - .5 + 1e-6))
    out.append(law.update(mode, now=t, model_time=frame * .05, frame=frame, speed=speed, error=error, drift=drift, cap=cap)[0])
  return out


def accel(values, speed=SPEED):
  return [v * speed**2 for v in values]


def test_sustained_offset_builds_one_bounded_trim_in_both_directions():
  left = accel(drive(SteadyCentering(), 20.))
  right = accel(drive(SteadyCentering(), 20., error=-.20))
  assert right == pytest.approx([-v for v in left])
  # It starts from zero, only ever grows towards the midpoint and stays at the bound.
  assert left[0] <= SteadyCentering.RATE * DT + 1e-12
  assert all(b >= a - 1e-12 for a, b in zip(left, left[1:]))
  assert left[-1] == pytest.approx(SteadyCentering.MAX_LAT_ACCEL)
  assert max(b - a for a, b in zip(left, left[1:])) <= SteadyCentering.RATE * DT + 1e-12


@pytest.mark.parametrize('speed', [5., 10., 20., 35.])
def test_keeps_the_existing_authority_at_every_speed(speed):
  out = drive(SteadyCentering(), 20., speed=speed, error=.45)
  assert max(map(abs, out)) <= PathRecovery.MAX_CURVATURE + 1e-12
  assert max(abs(v) * speed**2 for v in out) <= PathRecovery.MAX_LAT_ACCEL + 1e-12


def test_small_offsets_and_jitter_inside_the_band_request_nothing():
  law = SteadyCentering()
  out = []
  for n in range(2000):
    t = n * DT
    frame = n // 5
    wobble = .015 if frame % 2 else -.015
    out.append(law.update('measure', now=t, model_time=frame * .05, frame=frame, speed=SPEED, error=wobble)[0])
  assert not any(out)


def test_stored_trim_remains_when_the_car_reaches_the_midpoint():
  law = SteadyCentering()
  drive(law, 8., error=.15)
  stored = law.integral
  assert stored > 0.
  # The older logic released here, the car drifted out and the cycle began again.
  held = accel(drive(law, 10., start=8., error=0.))
  # The filtered offset takes a moment to settle, then the stored trim is the whole request.
  assert held[-1] == pytest.approx(law.integral) and stored <= law.integral <= 1.05 * stored
  assert max(abs(b - a) for a, b in zip(held, held[1:])) <= SteadyCentering.RATE * DT + 1e-12


def test_stored_trim_only_grows_for_an_offset_that_is_not_closing():
  closing, steady = SteadyCentering(), SteadyCentering()
  drive(closing, 6., error=.15, drift=-.05)
  drive(steady, 6., error=.15)
  assert closing.integral == 0. < steady.integral


def test_stored_trim_stops_at_the_bound_and_unwinds_at_once():
  law = SteadyCentering()
  drive(law, 60., error=.45)
  assert law.integral <= SteadyCentering.MAX_LAT_ACCEL
  before = law.integral
  drive(law, 3., start=60., error=-.10)
  assert law.integral < before


def test_lost_evidence_freezes_then_fades_without_a_step():
  law = SteadyCentering()
  before = accel(drive(law, 10.))[-1]
  frozen = accel(drive(law, SteadyCentering.HOLD_SECONDS - .02, mode='hold', start=10.))
  assert frozen == pytest.approx([before] * len(frozen))
  faded = accel(drive(law, 6., mode='hold', start=10. + SteadyCentering.HOLD_SECONDS - .02))
  assert faded[-1] == 0. and law.integral == 0.
  steps = [a - b for a, b in zip([before] + faded, faded)]
  assert 0. <= min(steps) and max(steps) <= SteadyCentering.FADE_RATE * DT + 1e-12


def test_brief_loss_resumes_from_the_same_request():
  law = SteadyCentering()
  before = drive(law, 10.)[-1]
  drive(law, .08, mode='hold', start=10.)
  after = drive(law, .02, start=10.08)
  assert after[0] == pytest.approx(before, abs=SteadyCentering.RATE * DT / SPEED**2 + 1e-12)


def test_maneuver_fades_quickly_and_the_driver_ends_it_at_once():
  law = SteadyCentering()
  before = accel(drive(law, 10.))[-1]
  released = accel(drive(law, .5, mode='release', start=10.))
  steps = [a - b for a, b in zip([before] + released, released)]
  assert released[-1] == 0. and law.integral == 0.
  assert 0. <= min(steps) and max(steps) <= SteadyCentering.RELEASE_RATE * DT + 1e-12
  law = SteadyCentering()
  drive(law, 10.)
  assert drive(law, .01, mode='driver', start=10.) == [0.] and law.integral == 0.


@pytest.mark.parametrize('bad', [dict(error=float('nan')), dict(speed=float('inf')), dict(speed=.2), dict(now=float('nan'))])
def test_invalid_input_requests_nothing(bad):
  law = SteadyCentering()
  drive(law, 10.)
  args = dict(now=10., model_time=10., frame=200, speed=SPEED, error=.2)
  assert law.update('measure', **{**args, **bad})[0] == 0.


def test_repeated_camera_frames_add_no_stored_trim():
  law = SteadyCentering()
  for n in range(500):
    law.update('measure', now=n * DT, model_time=0., frame=7, speed=SPEED, error=.3)
  assert law.integral == 0.


# The wrapper, with the same lane fixtures as the regression suite.
XS = [0., 2.5, 5., 7.5, 10., 12., 20., 30.]


def lane(offset=.20, path=-.20, width=3.4, prob=.97):
  def line(shift):
    return NS(x=XS, y=[offset - .04 + shift] * len(XS))
  return NS(frameId=0, laneLines=[None, line(-width / 2), line(width / 2)], laneLineProbs=[0., prob, prob],
            laneLineStds=[.1] * 3, position=NS(x=XS, y=[min(1., x / 12.) * path for x in XS]),
            meta=NS(laneChangeState='off', turnDirection='none'))


def tick(r, m, i, **changes):
  m.frameId = 100 + i // 5
  now = 50.01 + i * DT
  args = dict(now=now, model_time=50. + (i // 5) * .05, model_valid=True, speed=SPEED, curvature=0., driver_time=now - .005,
              override=False, enabled=True, active=True, conditional=True, matched_output=True, clearance_allowed=True,
              blinker=False, limited=False, confidence_pct=70)
  return r.update(m, **{**args, **changes})


def settled(seconds=10.):
  r, m = ModelPathRecovery(), lane()
  for i in range(round(seconds / DT)):
    value = tick(r, m, i)
  assert value > 0. and r.status['centering_mode'] == 'measure'
  return r, m, value, round(seconds / DT)


def test_wrapper_reports_version_and_continuous_state():
  r, _, value, _ = settled()
  status = r.status
  assert status['path_recovery_version'] == SteadyCentering.VERSION == 21
  assert status['path_recovery_state'] == 'recovering' and status['path_recovery_active'] and status['path_recovery_confirmed']
  assert status['centering_condition'] == 'consistent' and status['path_recovery_gate'] is None
  assert status['centering_lat_accel'] == pytest.approx(value * SPEED**2)
  assert status['centering_filtered_offset_m'] == pytest.approx(.20)


def test_correction_begins_without_a_confirmation_delay_and_never_steps():
  r, m = ModelPathRecovery(), lane()
  out = [tick(r, m, i) * SPEED**2 for i in range(1000)]
  assert 0. < out[10]
  assert max(abs(b - a) for a, b in zip(out, out[1:])) <= SteadyCentering.RATE * DT + 1e-9


@pytest.mark.parametrize('change', [dict(limited=True), dict(matched_output=False, limited=True), dict(clearance_allowed=False),
                                    dict(matched_output=False), dict(curvature=.003), dict(speed=36.)])
def test_brief_doubts_do_not_interrupt_the_request(change):
  r, m, before, start = settled()
  for i in range(start, start + 30):
    value = tick(r, m, i, **change) - change.get('curvature', 0.)
    assert value * change.get('speed', SPEED)**2 == pytest.approx(before * SPEED**2, abs=SteadyCentering.RATE * .3 + 1e-9)
  value = tick(r, m, start + 30)
  assert value == pytest.approx(before, rel=.2) and r.status['centering_mode'] == 'measure'


@pytest.mark.parametrize('loss', ['weak', 'width', 'far_offset', 'leaving_path'])
def test_lost_lane_freezes_then_fades(loss):
  r, m, before, start = settled()
  if loss == 'weak': m.laneLineProbs = [0., .4, .4]
  if loss == 'width': m = lane(width=4.4)
  if loss == 'far_offset': m = lane(offset=.6, path=-.3)
  if loss == 'leaving_path': m = lane(path=-.7)
  out = [tick(r, m, i) for i in range(start, start + 700)]
  assert r.status['centering_mode'] == 'hold'
  assert out[50] == pytest.approx(before) and out[-1] == 0.
  assert all(0. <= a - b <= SteadyCentering.FADE_RATE * DT / SPEED**2 + 1e-12 for a, b in zip(out, out[1:]))


def test_path_crossing_at_the_midpoint_keeps_measuring():
  # Held near the midpoint, the model still plans back to the side it prefers.
  r, m = ModelPathRecovery(), lane(offset=-.04)
  m.position = NS(x=XS, y=[.04 * (1. - x / 6.) for x in XS])
  for i in range(100):
    tick(r, m, i)
  assert r.geometry.condition == 'path_crossing'
  assert r.status['centering_mode'] == 'measure' and r.status['centering_condition'] == 'consistent'


@pytest.mark.parametrize('change,gate', [(dict(blinker=True), 'maneuver'), (dict(active=False), 'inactive'),
                                         (dict(model_valid=False), 'stale')])
def test_maneuver_braking_and_stale_data_fade_within_a_quarter_second(change, gate):
  r, m, before, start = settled()
  out = [before] + [tick(r, m, i, **change) for i in range(start, start + 25)]
  assert out[-1] == 0. and r.status['path_recovery_gate'] == gate
  assert all(0. <= a - b <= SteadyCentering.RELEASE_RATE * DT / SPEED**2 + 1e-12 for a, b in zip(out, out[1:]))
  assert r.status['centering_last_reset']['reason'] == gate
  # Afterwards it builds again from nothing.
  assert 0. < tick(r, m, start + 25) * SPEED**2 <= SteadyCentering.RATE * DT + 1e-9


def test_driver_steering_and_lane_change_end_the_request():
  r, m, _, start = settled()
  assert tick(r, m, start, override=True) == 0.
  assert r.status['centering_condition'] == 'driver' and r.steady.integral == 0.
  r, m, before, start = settled()
  m.meta.laneChangeState = 'laneChangeStarting'
  assert 0. <= tick(r, m, start) < before
  assert r.steady.integral == 0.


def test_disabled_or_unconditional_use_never_runs_the_new_law():
  r, m = ModelPathRecovery(), lane()
  assert not any(tick(r, m, i, enabled=False) for i in range(300))
  assert r.status['centering_condition'] == 'disabled'


# Closed loop against a synthetic model that keeps planning back to its own line.
def simulator():
  path = Path(__file__).resolve().parents[3] / 'tools' / 'ragepilot_centering_sim.py'
  spec = importlib.util.spec_from_file_location('ragepilot_centering_sim', path)
  module = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(module)
  return module


@pytest.mark.parametrize('preferred', [.22, -.22, .12, 0.])
def test_closed_loop_holds_the_midpoint_without_bursts(preferred):
  sim = simulator()
  result = sim.score(sim.run(preferred=preferred, seconds=60.))
  assert result['starts_per_min'] == 0. and result['snaps_per_min'] == 0.
  assert abs(result['mean_offset_cm']) < 3. and result['rms_offset_cm'] < 4.
  assert result['worst_jerk'] <= SteadyCentering.RATE + 1e-6


@pytest.mark.parametrize('rate,damping,delay', [(.25, .6, .5), (.25, 1., .1), (.6, .6, .5), (.6, 1., .3), (.9, 1., .1), (1.2, .6, .3)])
def test_closed_loop_stays_calm_across_model_and_steering_assumptions(rate, damping, delay):
  sim = simulator()
  result = sim.score(sim.run(rate=rate, damping=damping, delay=delay, seconds=60.))
  assert result['starts_per_min'] == 0. and result['snaps_per_min'] == 0. and result['travel_per_min'] < 1.
  # A stiff model needs more than the 0.12 m/s² bound. The car then improves without reaching the midpoint.
  needed = rate**2 * .22
  assert result['rms_offset_cm'] < (6. if needed < SteadyCentering.MAX_LAT_ACCEL else 22.)
