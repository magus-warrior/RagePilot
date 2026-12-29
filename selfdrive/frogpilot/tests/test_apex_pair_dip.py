"""Confidence hysteresis uses fresh lane geometry on each camera frame."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('case', ['recover', 'floor', 'expire', 'preview', 'weak', 'uncertain', 'driver', 'feedback'])
def test_pair_dip(monkeypatch, side, case):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 18.
  for i in range(176):
    frame = i//5
    m = lane(frame, .04, width=3.25)
    if frame >= 30:
      p = [.799, .80, .75, .851, .799, .86][frame-30]
      m.laneLineProbs[side] = .749 if case == 'floor' else .55 if case == 'weak' else .79 if case == 'expire' else p
      m.laneLineProbs[3-side] = .88
      if case == 'preview':
        edge = m.laneLines[side]
        edge.y = [y+(1 if side == 2 else -1)*.09*max(0., x-15.)/7.5 for x, y in zip(edge.x, edge.y)]
      if case == 'uncertain':
        m.laneLineStds[side] = .14
      cs.steeringPressed = case == 'driver'
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, stale=frame>=30 and case=='feedback')
    record(c, i)
    ref = c.camry_lane
    if i == 149:
      assert ref.active and ref.weight == 1.
      trusted = ref.trusted_at
    if i >= 150:
      if case == 'recover':
        assert ref.active and ref.runs == 1 and ref.weight == 1.
        if frame < 33:
          assert ref.trusted_at == trusted
      elif case == 'expire' and frame < 33:
        assert ref.active and ref.trusted_at == trusted
      else:
        assert not ref.active
        break
