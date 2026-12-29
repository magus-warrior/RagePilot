from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls.lib.ragepilot_camry import RagePilotController

from openpilot.selfdrive.frogpilot.tests import test_camry_lane_reference as camry
from openpilot.selfdrive.frogpilot.tests import test_single_line_clearance as single
from openpilot.selfdrive.frogpilot.tests import test_wide_lane as wide
from openpilot.selfdrive.frogpilot.tests.test_ragepilot_camry import fixture


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('wide_lane', [False, True], ids=["single", "wide"])
def test_apex_lanes(monkeypatch, side, wide_lane):
  c, cs = camry.setup()
  c.LaC = RagePilotController(fixture()[0], None)
  c.starpilot_path_recovery = r = c.LaC.recovery
  c.camry_lane = c.LaC.lane
  # Hold the input geometry fixed to isolate curvature selection from vehicle response.
  for i in range(501):
    if wide_lane:
      m = wide.scene(-side, width=3.09 if i < 100 or i == 500 else 4.10)
      cs.steeringTorque = side*68. if 180 <= i < 197 else 0.
    else:
      m = single.scene(side)
      cs.leftBlinker = i == 500
    m.action = NS(desiredCurvature=0.)
    m.frameId = i//5
    value = camry.tick(monkeypatch, c, cs, i, m)
    camry.record(c, i)
    s = r.status
    if wide_lane and i == 170:
      assert s['wide_lane_cue'] == 'choose', s.get('wide_lane_blocked_by')
    if wide_lane and i == 197:
      assert s['wide_lane_cue'] == ('left' if side > 0 else 'right')
    if i == 499:
      # Apex steers from a lone reliable marking instead of leaving it to the additive fallback.
      assert s['centering_reference'] == ('wide' if wide_lane else 'single')
      if wide_lane:
        assert s['wide_lane_request_ticks'] > 0
      else:
        assert s['lane_reference_source'] == 'single' and s['lane_reference_source_ticks']['single'] > 0
        assert s['lane_reference_side'] == ('left' if side > 0 else 'right')
        assert s['lane_reference_weight'] == 1.
      assert value * side * (-1 if wide_lane else 1) > 0
  assert value == 0 and s['wide_lane_side'] is None
