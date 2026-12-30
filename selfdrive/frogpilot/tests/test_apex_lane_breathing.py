"""Camera bounce spreads both markings at once. Only one marking leaving is a split."""
from math import pi, sin

import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_memory import drive, road
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory


@pytest.fixture
def dropped(monkeypatch):
  frames, follow = [], LaneMemory.follow_steady

  def note(memory, moved, width):
    frames.append((memory.frame, moved))
    follow(memory, moved, width)
  monkeypatch.setattr(LaneMemory, 'follow_steady', note)
  return frames


@pytest.mark.parametrize('sign', [-1., 1.])
@pytest.mark.parametrize('swing', [.07, .08])
@pytest.mark.parametrize('period', [14.4, 24.])
def test_bounce_keeps_both_markings(monkeypatch, dropped, sign, swing, period):
  # Suspension bounce, .7 to 1.2 s. The midpoint moves a quarter of the width.
  def make(f):
    w = swing*sin(2*pi*f/period)
    return road(f, 1, offset=.02+sign*.25*w, width=3.3+w, stds=(.12, .12))
  rows, a = drive(monkeypatch, make, 160, speed=15.)
  assert not dropped
  assert all(r[0] for r in rows[300:]) and a.lines.side == 0


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('rate', [.10, .20, .40])
@pytest.mark.parametrize('bounce', [0., .02])
def test_one_marking_leaving_is_still_a_split(monkeypatch, dropped, side, rate, bounce):
  def make(f):
    return road(f, side, offset=0., width=3.3+bounce*sin(2*pi*f/31), out=rate*.05*max(0, f-60))
  drive(monkeypatch, make, 60+round(.36/rate*20)+4, speed=15.)
  assert dropped and dropped[0][1] == side-1
  # Before the marking has moved far enough to matter.
  assert rate*.05*(dropped[0][0]-60) <= .32
