"""A short paint gap must not hand steering back and forth. A lone marking counts for less than a pair."""
from types import SimpleNamespace as NS

import numpy as np
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_memory import drive, road
from openpilot.selfdrive.toad_modeld.apex_observer import ApexObserver


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('seconds', [.7, .9])
def test_apex_stays_through_a_short_gap(monkeypatch, side, seconds):
  end = 60 + round(seconds*20)
  rows, a = drive(monkeypatch, lambda f: road(f, side, **(dict(near=.04, other=.04) if 60 <= f < end else {})), end+30, speed=18.)
  assert all(r[0] for r in rows[300:])
  # Authority fades and returns without a step.
  weight = [r[1] for r in rows[300:]]
  assert max(abs(np.diff(weight))) <= .11
  assert min(weight) < .7 and weight[-1] == 1.


@pytest.mark.parametrize('side', [1, 2])
def test_a_long_gap_still_hands_over(monkeypatch, side):
  rows, _ = drive(monkeypatch, lambda f: road(f, side, **(dict(near=.04, other=.04) if f >= 60 else {})), 100, speed=18.)
  released = next(i for i, r in enumerate(rows) if i > 300 and not r[0])
  assert 100 < released-300 <= 130
  assert not any(r[0] for r in rows[released:])


@pytest.mark.parametrize('offset', [-.08, .08])
def test_a_lone_marking_moves_the_estimate_less(offset):
  def step(condition):
    o = ApexObserver()
    o.state[:] = 0.
    o.covariance = np.diag([.03**2, .08**2, .05**2, .025**2])
    o._correct(.05, 18., NS(lane_offset=offset, lane_slope=0., condition=condition), True)
    return o.state[0]
  assert 0. < step('single')/step('consistent') < .5
