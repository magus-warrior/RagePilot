"""Test the regular-speed memory candidate with matched zero torque returns."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_apex_lanes import camry, fixture, RagePilotController
from openpilot.tools.ragepilot_offline.apex_lane_memory import ApexLaneMemory, LowSpeedApex


def run(monkeypatch, *, weak=2, change=None, speed=20., controller=ApexLaneMemory):
  c, cs = camry.setup()
  cs.vEgo = speed
  c.LaC = RagePilotController(fixture()[0], None)
  c.starpilot_path_recovery = c.LaC.recovery
  c.camry_lane = c.LaC.lane = lane = controller()
  samples = []
  for i in range(230):
    frame = i//5
    m = camry.lane(frame, .08, width=3.45)
    if 30 <= frame < 30+weak:
      m.laneLineProbs[2] = .4
    if change:
      change(frame, m, cs)
    c.desired_curvature = camry.tick(monkeypatch, c, cs, i, m)
    camry.record(c, i)
    samples.append((lane.active, lane.reason, lane.good, c.desired_curvature))
  return samples


@pytest.mark.parametrize('weak', [1, 2])
def test_never_steer_from_memory(monkeypatch, weak):
  rows = run(monkeypatch, weak=weak)
  assert rows[149][0]
  end = 150+5*weak
  for active, reason, good, selected in rows[150:end]:
    assert not active and reason == 'paint_gap' and good == 0 and selected == 0.
  assert not any(row[0] for row in rows[end:end+10])
  assert rows[end+10][:3] == (True, 'lane', 3)


@pytest.mark.parametrize('veto', ['long', 'driver', 'width', 'offset', 'blinker', 'turn', 'stale_frame'])
def test_gap_history_discarded(monkeypatch, veto):
  def change(frame, m, cs):
    if frame == 31:
      cs.steeringPressed = veto == 'driver'
      cs.leftBlinker = veto == 'blinker'
      if veto == 'stale_frame':
        m.frameId -= 1
      if veto == 'turn':
        m.meta.turnDirection = 'left'
    if frame >= 32 and veto in ('width', 'offset'):
      for side in (1, 2):
        step = .055 if veto == 'offset' else (.04 if side == 2 else -.04)
        m.laneLines[side].y = [y+step for y in m.laneLines[side].y]
  rows = run(monkeypatch, weak=3 if veto == 'long' else 2, change=change)
  assert not any(row[0] for row in rows[150:190])


def test_low_speed_does_not_borrow_history(monkeypatch):
  rows = run(monkeypatch, speed=7.)
  assert rows[149][0]
  assert not any(row[0] or row[1] == 'paint_gap' for row in rows[150:195])


@pytest.mark.parametrize("side", [1, 2])
def test_transient_marking_move(monkeypatch, side):
  def change(frame, m, cs):
    if 30 <= frame < 33:
      m.laneLines[side].y = [v+(.09 if side == 2 else -.09) for v in m.laneLines[side].y]

  clean = run(monkeypatch, weak=0)
  base = run(monkeypatch, weak=0, change=change, controller=LowSpeedApex)
  trial = run(monkeypatch, weak=0, change=change)
  assert all(row[0] for row in trial[150:])
  def deviation(rows):
    return sum(abs(a[3]-b[3]) for a, b in zip(rows, clean))
  assert deviation(trial) < deviation(base)


def test_both_edges_move_together(monkeypatch):
  def change(frame, m, cs):
    if frame >= 30:
      for side in (1, 2):
        m.laneLines[side].y = [v+.045 for v in m.laneLines[side].y]

  assert run(monkeypatch, weak=0, change=change) == run(monkeypatch, weak=0, change=change, controller=LowSpeedApex)


@pytest.mark.parametrize('side,expected', [(1, 'right'), (2, 'left')])
def test_stable_marking_requires_measured_width_and_one_outward_jump(monkeypatch, side, expected):
  for shift, start, accepted in ((.09, 30, True), (.09, 15, False), (.02, 30, False), (-.09, 30, False)):
    lane = ApexLaneMemory()

    def move(frame, model, cs):
      if start <= frame < start+3:
        paint = model.laneLines[side]
        paint.y = [y + shift*(1 if side == 2 else -1) for y in paint.y]

    anchors = []
    def tick(frame, model, cs):
      if lane.anchor is not None:
        anchors.append(lane.anchor)
      move(frame, model, cs)

    run(monkeypatch, weak=0, change=tick, controller=lambda: lane)
    assert set(anchors) == ({expected} if accepted else set())
    assert lane.anchor_count == (3 if accepted else 0)
    assert lane.anchor is None


@pytest.mark.parametrize('moving,steady,accepted', [
  (.029, 0., False), (.031, 0., True),
  (.065, .014, True), (.065, .016, False),
])
@pytest.mark.parametrize('side', [1, 2])
def test_line_motion_thresholds(monkeypatch, moving, steady, accepted, side):
  lane = ApexLaneMemory()

  def change(frame, model, cs):
    if frame == 30:
      for index, distance in ((side, moving), (3-side, steady)):
        line = model.laneLines[index]
        line.y = [y + (distance if side == 2 else -distance) for y in line.y]

  run(monkeypatch, weak=0, change=change, controller=lambda: lane)
  assert lane.anchor_count == int(accepted)
