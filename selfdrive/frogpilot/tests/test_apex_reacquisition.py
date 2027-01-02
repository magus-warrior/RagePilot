"""A fresh pair may win a width dispute. A signal or a missing frame cannot."""
import pytest
from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import (
  record,
  setup_mode,
  tick,
)
from openpilot.selfdrive.toad_modeld.lane_memory import LaneMemory


def drive(mp, cs, c, model):
  for i in range(5*model.frameId, 5*model.frameId+5):
    c.desired_curvature = tick(mp, c, cs, i, model)
    record(c, i)


@pytest.mark.parametrize('kind', ['touch', 'camera', 'lane_change'])
@pytest.mark.parametrize('offset', [-.10, 0., .10])
def test_parallel_new_lane_after_interruption(monkeypatch, kind, offset):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  lane = c.camry_lane
  for f in range(41):
    inside = 20 <= f < 26
    cs.steeringPressed = inside and kind == 'touch'
    cs.leftBlinker = inside and kind == 'lane_change'
    if kind == 'camera' and inside:
      continue
    model = road(f, width=3.2 if f < 23 else 3.4, offset=0. if f < 23 else offset)
    if cs.leftBlinker:
      model.meta.laneChangeState = 'preLaneChange' if f < 22 else 'laneChangeStarting'
    drive(monkeypatch, cs, c, model)
    if f == 19:
      assert lane.active and lane.weight == 1.
    if inside:
      assert not lane.active and not lane.holding
    if f == 22:
      assert (lane.memory.width is None) == cs.leftBlinker
    if f == 30:
      assert lane.active and lane.memory.side == 0
  assert lane.weight == 1. and lane.memory.width == pytest.approx(3.4)


@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('change', [False, True])
def test_signal_before_change_keeps_dispute(monkeypatch, moving, change):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  a = c.camry_lane
  for f in range(128):
    out = min(.28, .04*max(0, f-39)) if f < 70 else .18
    m = road(f, moving, offset=0., out=out)
    cs.leftBlinker = 100 <= f < 108
    if cs.leftBlinker:
      m.meta.laneChangeState = 'laneChangeFinishing' if change and f >= 104 else 'preLaneChange'
    if f >= 108 and change:
      m = road(f, moving, offset=0., width=3.5)
    drive(monkeypatch, cs, c, m)
    if f >= 100 and (not change or f < 104):
      assert a.memory.ambiguous and a.memory.width == pytest.approx(3.2)
      assert not a.active and not a.holding
    if f == 104 and change:
      assert not a.memory.ambiguous and a.memory.width is None and a.memory.left_out is None
  assert a.active == change


@pytest.mark.parametrize('moving', [1, 2])
@pytest.mark.parametrize('path', ['old', 'toward', 'missing', 'away'])
def test_gap_needs_pair_support_across_the_preview(moving, path):
  mem = LaneMemory()
  for f in range(12):
    mem.update(road(f, moving, offset=0.), 20., .05*f, None, 3.2)
  prior = mem.width_at
  for f in range(17, 100):
    m = road(f, moving, offset=0., out=.18)
    if path == 'missing':
      m.position.x = m.position.x[:6]
      m.position.y = m.position.y[:6]
    elif path != 'old':
      sign = (1 if moving == 2 else -1)*(1 if path == 'toward' else -1)
      m.position.y = [y+sign*.10*min(1., x/25.) for x, y in zip(m.position.x, m.position.y)]
    for _ in range(5):
      mem.update(m, 20., .05*f, None, 3.2)
    assert mem.ambiguous and not mem.ready and mem.width_at == prior
