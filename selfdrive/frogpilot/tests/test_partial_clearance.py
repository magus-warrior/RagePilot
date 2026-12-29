from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.ragepilot_camry import RagePilotController
from openpilot.selfdrive.frogpilot.tests import test_camry_lane_reference as camry
from openpilot.selfdrive.frogpilot.tests.test_single_line_clearance import scene
from openpilot.selfdrive.frogpilot.tests.test_ragepilot_camry import fixture
from openpilot.selfdrive.toad_modeld.single_line_clearance import check_boundary


def road(side, room=.12):
  m = scene(side, distance=1.30, width=3.25)
  m.roadEdges[int(side > 0)].y[2] = side*(1.545 + .25 + .60 + room) - .04
  m.action = NS(desiredCurvature=0.)
  return m


def fallback_only(c):
  """Keep Apex from taking the line, to test the additive fallback alone."""
  c.LaC.lane._clearance_target = lambda *args: None


@pytest.mark.parametrize('side', [-1, 1])
def test_partial_room(side):
  m = road(side)
  assert check_boundary(m, 16., .04) == (None, 'edge_margin')
  b, reason = check_boundary(m, 16., .04, allow_partial=True)
  assert reason == 'partial_clearance' and b.partial and b.error == pytest.approx(.07)
  for veto in ('edge', 'uncertain', 'opposite', 'weak', 'bend', 'opening', 'near', 'wide', 'gap'):
    m = road(side, .07 if veto == 'edge' else .12)
    strong = 1 if side > 0 else 2
    if veto == 'uncertain':
      m.roadEdgeStds[strong-1] = .5
    if veto == 'opposite':
      m.laneLines[3-strong].y = [side*1.70-.04]*6
    if veto == 'weak':
      m.laneLineProbs[strong] = .89
    if veto == 'bend':
      m.laneLines[strong].y[2] += .02
    if veto == 'opening':
      m.position.y[1] = side*.08
    if veto == 'near':
      m.roadEdges[strong-1].y[1] = -side*1.0
    if veto == 'gap':
      m.laneLines[strong].y[0] = -side*.91-.04
    assert check_boundary(m, 16., .04, confidence_floor=.6, allow_partial=True, require_wide=veto == 'wide')[0] is None, veto


@pytest.mark.parametrize('side', [-1, 1])
def test_apex_partial(monkeypatch, side):
  c, cs = camry.setup()
  c.LaC = RagePilotController(fixture()[0], None)
  c.starpilot_path_recovery = r = c.LaC.recovery
  c.camry_lane = c.LaC.lane
  fallback_only(c)
  m = road(side)
  for i in range(180):
    m.frameId = i//5
    cs.rightBlindspot = i == 170
    value = camry.tick(monkeypatch, c, cs, i, m)
    camry.record(c, i)
    if i < 100 or i >= 170:
      assert value == 0.
    if i == 169:
      assert 0. < value*side*16**2 <= .06, (r.status['visible_line_check'], r.status['centering_condition'])
      assert r.status['visible_line_target_m'] == pytest.approx(1.37)


@pytest.mark.parametrize('cause', ['driver', 'brake', 'signal', 'junction', 'stale', 'bend', 'edge', 'full'])
def test_partial_release(monkeypatch, cause):
  c, cs = camry.setup()
  c.LaC = RagePilotController(fixture()[0], None)
  c.starpilot_path_recovery = c.LaC.recovery
  c.camry_lane = c.LaC.lane
  fallback_only(c)
  m = road(1)
  for i in range(151):
    m.frameId = i//5
    if i == 150:
      cs.steeringPressed = cause == 'driver'
      cs.brakePressed = cause == 'brake'
      cs.leftBlinker = cause == 'signal'
      if cause == 'junction':
        c.no_junction_until = 0.
      if cause == 'bend':
        m.action.desiredCurvature = .0006
      if cause in ('edge', 'full'):
        m = road(1, .04 if cause == 'edge' else .40)
        m.frameId = i//5
    value = camry.tick(monkeypatch, c, cs, i, m, stale=i == 150 and cause == 'stale')
    camry.record(c, i)
    if i == 149:
      assert value > 0.
  assert value == m.action.desiredCurvature


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('cause', ['none', 'driver', 'brake', 'signal', 'junction', 'stale', 'blind', 'obstruction'])
def test_apex_takes_the_line(monkeypatch, cause, side):
  c, cs = camry.setup()
  c.LaC = RagePilotController(fixture()[0], None)
  c.starpilot_path_recovery = c.LaC.recovery
  c.camry_lane = c.LaC.lane
  m, peak = road(side), 0.
  for i in range(241):
    m.frameId = i//5
    if i == 240:
      cs.steeringPressed = cause == 'driver'
      cs.brakePressed = cause == 'brake'
      cs.leftBlinker = cause == 'signal'
      cs.leftBlindspot = cs.rightBlindspot = cause == 'blind'
      if cause == 'junction':
        c.no_junction_until = 0.
      if cause == 'obstruction':
        m.roadEdges[int(side > 0)].y = [side*1.10-.04]*6
    # Carry the previous command, so the request can build past one step.
    value = c.desired_curvature = camry.tick(monkeypatch, c, cs, i, m, stale=i == 240 and cause == 'stale')
    camry.record(c, i)
    if i < 95:
      assert not c.LaC.lane.active
    if i == 239:
      assert c.LaC.lane.active and c.LaC.lane.clearing and c.LaC.lane.weight == 1.
      peak = value*side*16**2
      assert .02 < peak < .50
  if cause == 'none':
    assert c.LaC.lane.active and value*side > 0.
  else:
    assert not c.LaC.lane.active and abs(value)*16**2 < peak
