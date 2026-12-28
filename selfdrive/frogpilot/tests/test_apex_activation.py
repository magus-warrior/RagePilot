"""Exercise the Apex instance selected by the vehicle controller."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


@pytest.mark.parametrize('mode_switch', [False, True])
def test_full_apex_at_twelve_mph(monkeypatch, mode_switch):
  c, cs = setup_mode('solo' if mode_switch else 'apex')
  if mode_switch:
    c.LaC.set_mode('apex')
    c.camry_lane = c.LaC.lane
    c.starpilot_path_recovery = c.LaC.recovery
  cs.vEgo = 12*.44704
  for i in range(200):
    m = lane(i//5, 0., width=3.45)
    m.action.desiredCurvature = .001
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
  status = c.starpilot_path_recovery.status
  assert status['lane_reference_active'], status['lane_reference_reason']
  assert status['lane_reference_weight'] == 1.
  assert status['centering_reference'] == 'midpoint'
  assert c.desired_curvature == pytest.approx(0., abs=1e-7)


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('veto', [None, 'wheel', 'model', 'uncertain', 'fork', 'line', 'sharp', 'preview'])
def test_apex_acquires_agreeing_bend(monkeypatch, side, veto):
  c, cs = setup_mode('apex')
  cs.vEgo = 13.4
  k = side*(.0042 if veto == 'sharp' else .00361)
  c.curvature = 0. if veto == 'wheel' else side*.00348
  c.desired_curvature = k
  if veto == 'fork':
    c.no_junction_until = 0.
  for i in range(160):
    m = lane(i//5, offset=.04, width=3.26, k=k)
    m.action.desiredCurvature = 0. if veto == 'model' else k
    if veto == 'uncertain':
      m.laneLineProbs[1] = .85
    if veto == 'line':
      edge = m.laneLines[2]
      edge.y = [y-.0005*side*x*x for x, y in zip(edge.x, edge.y)]
    if veto == 'preview':
      for edge in m.laneLines[1:]:
        edge.y = [y-.001*side*max(x-10., 0.)**2 for x, y in zip(edge.x, edge.y)]
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if veto:
      assert not c.camry_lane.active
  if not veto:
    assert c.camry_lane.active, c.camry_lane.reason
    assert c.camry_lane.weight == 1.
    assert abs(c.desired_curvature-k)*cs.vEgo**2 < .1


def test_width_confirmation_survives_paired_pending_steps(monkeypatch):
  c, cs = setup_mode('apex')
  cs.vEgo = 16.
  reasons = []
  for i in range(260):
    w = {30:3.3, 32:3.5}.get(i//5, 3.4)
    m = lane(i//5, offset=.04+(w-3.4)/2, width=w)
    c.steer_limited = i in (198, 212, 226)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, returned=21 if i in (199, 213, 227) else 0)
    record(c, i, 21/1500 if i in (197, 211, 225) else 0.)
    reasons.append(c.camry_lane.reason)
  assert reasons[160] == 'width'
  assert reasons[190] == 'lane'
  for pending in (198, 212, 226):
    assert reasons[pending:pending+2] == ['pending_step', 'lane']


@pytest.mark.parametrize('veto', ['wheel', 'junction', 'feedback', 'driver', 'confidence', 'model'])
def test_bend_releases_during_correction(monkeypatch, veto):
  c, cs = setup_mode('apex')
  cs.vEgo = 13.4
  k = -.00361
  c.curvature = c.desired_curvature = k
  for i in range(151):
    m = lane(i//5, offset=.16, width=3.26, k=k)
    m.action.desiredCurvature = k
    if i == 150:
      if veto == 'driver':
        cs.steeringPressed = True
      if veto == 'junction':
        c.no_junction_until = 0.
      if veto == 'wheel':
        c.curvature = k-.00065
      if veto == 'confidence':
        m.laneLineProbs[1] = .85
      if veto == 'model':
        m.action.desiredCurvature = k+.0006
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, stale=i == 150 and veto == 'feedback')
    record(c, i)
    if i == 149:
      assert c.camry_lane.active and c.camry_lane.weight == 1.
  assert not c.camry_lane.active
