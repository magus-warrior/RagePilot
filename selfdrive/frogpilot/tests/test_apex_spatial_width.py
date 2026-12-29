"""Apex should distinguish a noisy width history from an opening ahead."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


@pytest.mark.parametrize('direction', [-1., 1.])
@pytest.mark.parametrize('split', ['none', 'early', 'current', 'sustained'])
def test_width_reversals_and_spatial_evidence(monkeypatch, direction, split):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 14.
  # A pair of brief symmetric excursions, followed by slow lateral motion.
  widths = [3.]*42 + [3.04, 3.08, 3.04, 3.0]*2 + [3.+min(.14, .01*i) for i in range(20)]
  if split != 'sustained':
    widths[59] = 3.04
  outcomes = []
  for i in range(5*len(widths)):
    frame = i//5
    width = widths[frame]
    shift = direction*(.5 if split == 'sustained' else .25)*max(0., width-3.) if frame >= 50 else 0.
    m = lane(frame, .04+shift, width=width)
    m.laneLineStds[1:3] = [.07, .07]
    if (split == 'early' and 20 <= frame < 35) or (split == 'current' and frame >= 60):
      edge = m.laneLines[2 if direction > 0 else 1]
      edge.y = [y+direction*.12*max(0., x-12.)/16. for x, y in zip(edge.x, edge.y)]
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if i % 5 == 0:
      outcomes.append((c.camry_lane.reason, c.camry_lane.weight))
  assert set(outcomes[40:63]) == {('lane', 1.)}
  if split == 'none':
    assert set(outcomes[63:]) == {('lane', 1.)}
  else:
    assert outcomes[65][0] == 'changing_width'
