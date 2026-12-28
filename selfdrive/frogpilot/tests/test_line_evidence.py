import pytest
from openpilot.selfdrive.frogpilot.diagnostics import line_clearance_evidence
from openpilot.selfdrive.frogpilot.tests.test_single_line_clearance import scene


@pytest.mark.parametrize('sign', [-1, 1])
def test_rejected_clearance_evidence(sign):
  m = scene(sign, distance=.91, width=3.26)
  m.position.y[1] = sign * .05
  m.roadEdges[0 if sign < 0 else 1].y = [sign * 3. - .04] * 6
  e = line_clearance_evidence(m, 21., .6)
  assert e['side'] == ('left' if sign > 0 else 'right')
  assert e['gap_m'] == [.91, .96, .91, .91]
  assert e['opposite_m'] == [2.35, 2.30, 2.35, 2.35]
  assert e['far_room_m'] == [2.15, 2.10, 2.15, 2.15]
  assert e['lookahead_m'] == 16.8
  assert line_clearance_evidence(m, 2., .6) is None
  m.roadEdgeStds = []
  assert line_clearance_evidence(m, 21., .6) is None
