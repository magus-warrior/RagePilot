import pytest

from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('outward', [True, False])
def test_apex_drift_entry(monkeypatch, side, outward):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 18.
  weights = []
  for i in range(140):
    frame = i//5
    rate = side*(.035 if outward else -.035)
    m = lane(frame, side*.15+rate*.05*frame, slope=rate/cs.vEgo, width=3.2)
    before = c.desired_curvature
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    ref = c.camry_lane
    if ref.active:
      assert abs(c.desired_curvature-before)*cs.vEgo**2 <= .008001
      if i % 5 == 0:
        weights.append(ref.weight)
  assert len(weights) >= 20
  assert weights[15] == pytest.approx(1. if outward else .8)
  cs.steeringPressed = True
  tick(monkeypatch, c, cs, 140, lane(28, side*.15, width=3.2))
  assert not ref.active
