"""Small lane errors get a gentle answer in unified Apex. Real departures keep full effort."""
import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.ragepilot_camry import LowSpeedApex


def feedback(offset, drift=0., speed=20.):
  c = LowSpeedApex(observer=True)
  c.speed, c.observer_share, c.offset, c.tick_now, c.prior = speed, 1., offset, 1., 0.
  c.observer.predict = lambda *_: (offset, drift, 0.)
  return c._goal(0.)


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('speed', [12., 16., 20., 30.])
def test_center_is_gentle_and_departure_is_not(side, speed):
  near = feedback(side*.02, speed=speed)/(side*.02)
  far = feedback(side*.20, speed=speed)/(side*.20)
  assert 0. < near < .6
  assert far > 2.*near


@pytest.mark.parametrize('side', [-1., 1.])
def test_drift_jitter_at_the_center_is_damped_gently(side):
  assert 0. < feedback(0., side*.05)/(side*.05) < 1.4
  assert feedback(side*.20, side*.02)*side > .20


def test_effort_never_falls_as_the_error_grows():
  values = [feedback(x) for x in np.linspace(0., .5, 101)]
  assert all(b >= a for a, b in zip(values, values[1:]))
  assert max(np.diff(values)) < .02
