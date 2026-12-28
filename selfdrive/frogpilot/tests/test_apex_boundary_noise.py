"""Check Apex through short variations in the fit of a visible marking."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


def bent_frame(frame, k, noisy):
  m = lane(frame, offset=.04, width=3.2, k=k)
  m.action.desiredCurvature = k
  if noisy:
    # A local fit moves the two boundaries apart. The midpoint stays put.
    for sign, line in zip((-1., 1.), m.laneLines[1:]):
      line.y = [y + sign*.00035*min(x, 10.)**2 for x, y in zip(line.x, line.y)]
  return m


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('veto', [None, 'wheel', 'model', 'fork', 'signal', 'edge', 'confidence', 'stale', 'sharp', 'sustained'])
def test_brief_boundary_noise(monkeypatch, side, veto):
  c, cs = setup_mode('apex')
  cs.vEgo = 13.
  k = side*.00255
  c.curvature = c.desired_curvature = k
  ref = c.camry_lane
  for i in range(175):
    noisy = 150 <= i < (170 if veto == 'sustained' else 165)
    m = bent_frame(i//5, k, noisy)
    if i == 150:
      assert ref.active and ref.weight == 1.
      trusted = ref.trusted_at
      if veto == 'wheel':
        c.curvature = -k
      if veto == 'model':
        m.action.desiredCurvature = -k
      if veto == 'fork':
        c.no_junction_until = 0.
      if veto == 'signal':
        cs.leftBlinker = True
      if veto == 'edge':
        m.roadEdges = [m.laneLines[2]]
        m.roadEdgeStds = [.1]
      if veto == 'confidence':
        m.laneLineProbs[1] = .59
      if veto == 'sharp':
        m = bent_frame(i//5, side*.0042, False)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, stale=i == 150 and veto == 'stale')
    record(c, i)
    if i < 150:
      continue
    if veto and (veto != 'sustained' or i >= 165):
      assert not ref.active and not ref.holding
      return
    assert ref.active and ref.runs == 1 and ref.weight == 1.
    if noisy:
      assert ref.hysteresis == 'curvature' and ref.trusted_at == trusted
    else:
      assert ref.hysteresis is None and ref.trusted_at > trusted


def test_boundary_noise_keeps_history_without_starting_on_the_spike(monkeypatch):
  c, cs = setup_mode('apex')
  cs.vEgo = 13.
  k = c.curvature = c.desired_curvature = .00255
  for i in range(41):
    m = bent_frame(i//5, k, i//5 == 7)
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    assert c.camry_lane.active == (i == 40)


@pytest.mark.parametrize('acquired', [False, True])
def test_precise_paint_uses_tighter_entry_than_continuation(monkeypatch, acquired):
  c, cs = setup_mode('apex')
  for i in range(161):
    m = lane(i//5, offset=.04, width=3.35)
    m.laneLineProbs[1:] = [.78, .83]
    std = .075 if acquired and i < 140 else .085
    m.laneLineStds[1:] = [std, std]
    if i == 160:
      m.laneLineProbs[2] = .59
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    assert c.camry_lane.active == (acquired and 35 <= i < 160)
