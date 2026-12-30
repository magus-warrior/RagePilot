"""The short arc should resist stripe jitter and still follow real bends."""
from math import pi, sin
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory


def road(frame, side, *, bow=0., curve=0.):
  # At 20 m/s the short fit spans 16 m. The long fit samples 0, 12.5 and 25 m.
  xs = [i*.5 for i in range(81)]
  def line(y):
    return NS(x=xs, y=[y-.04 + .5*curve*x*x + bow*sin(2.*pi*x/25.) for x in xs])
  return NS(frameId=frame, laneLines=[None, line(-1.545), line(1.545)],
            laneLineProbs=[0., .10 if side == 2 else .95, .10 if side == 1 else .95],
            laneLineStds=[0., .08, .08], roadEdges=[line(-4.), line(4.)], roadEdgeStds=[.1, .1],
            position=line(0.))


def measure(memory, frame, side, **kwargs):
  memory.update(road(frame, side, **kwargs), 20., frame*.05, None, 3.09)
  assert memory.reason is None
  return memory.recent[-1][1].road_curvature*400.


@pytest.mark.parametrize('side', [1, 2])
def test_one_stripe_rejects_alternating_bow(side):
  memory = LaneMemory()
  for frame in range(8):
    for _ in range(5):
      arc = measure(memory, frame, side, bow=.012*(-1)**frame)
    if frame == 0:
      assert abs(arc) > .05
    if frame % 2:
      assert arc == pytest.approx(0., abs=1.e-8)
  # A consistent bend on both fits must be used on the first image.
  for frame, curve in enumerate([.001, -.001, 0.], 8):
    assert measure(memory, frame, side, curve=curve) == pytest.approx(curve*400., abs=1.e-8)


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('event', ['pair', 'opposite', 'gap', 'missing', 'split'])
def test_single_arc_history_is_local_to_one_marking(side, event):
  m = LaneMemory()
  for frame in range(8):
    measure(m, frame, side, bow=.012)
  other = 3-side if event == 'opposite' else side
  if event == 'pair':
    assert measure(m, 8, 0, bow=-.012) == pytest.approx(measure(LaneMemory(), 8, 0, bow=-.012))
  if event == 'missing':
    bad = road(8, side)
    bad.laneLineProbs = [0., 0., 0.]
    m.update(bad, 20., .40, None, 3.09)
    assert not m.ready
  if event == 'split':
    m.follow_steady(2-side, 3.09)
  i = 12 if event == 'gap' else 9 if event in ('pair', 'missing') else 8
  assert measure(m, i, other, bow=-.012) == pytest.approx(measure(LaneMemory(), i, other, bow=-.012))


@pytest.mark.parametrize('side', [1, 2])
def test_sharp_turn_rejected_before_single_arc_filter(side):
  m = LaneMemory()
  for frame in range(8):
    measure(m, frame, side, bow=.012)
  m.update(road(8, side, curve=.003), 20., .4, None, 3.09)
  assert m.reason == 'turn' and not m.ready
