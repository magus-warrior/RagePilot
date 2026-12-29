import pytest

from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('veto', [None, 'uncertain', 'opening', 'stale', 'driver', 'weak'])
def test_returned_width_does_not_restart_acquisition(monkeypatch, side, veto):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  widths = [3.286]*35 + [3.216, 3.264, 3.295, 3.315, 3.331, 3.339, 3.286, 3.234]
  for i in range(211):
    frame = i//5
    last = frame == 42
    m = lane(frame, side*.12, width=3.34 if last and veto == 'opening' else widths[frame])
    m.laneLineStds[1:3] = [.06, .06]
    if last:
      m.laneLineProbs[1:3] = [.846, .883]
      if veto == 'weak':
        m.laneLineProbs[1] = .55
      if veto == 'uncertain':
        m.laneLineStds[1] = .13
      edge = m.laneLines[2 if side > 0 else 1]
      edge.y = [y+side*.065*min(1., max(0., x-10.)/6.) for x, y in zip(edge.x, edge.y)]
      cs.steeringPressed = veto == 'driver'
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, stale=last and veto == 'stale')
    record(c, i)
    ref = c.camry_lane
    if i == 209:
      assert ref.active and ref.weight == 1.
      trusted = ref.trusted_at
  if veto:
    assert not ref.active
  else:
    assert ref.active and ref.weight == 1. and ref.runs == 1
    assert ref.trusted_at == trusted
