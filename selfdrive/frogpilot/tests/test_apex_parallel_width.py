"""Exercise the first long-window width decision, including repeated crossings."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


def crossing(monkeypatch, side, *, shift, preview=0., veto=None):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 18.
  # Last-five medians cross 12 cm in both directions with a quiet short window.
  growth = [0.]*48 + [.047, .082, .116, .126, .117, .126, .125, .116, .115, .118, .127, .128, .125, .115, .114, .116]
  out = []
  for i in range(len(growth)*5):
    frame = i//5
    extra = growth[frame]
    m = lane(frame, offset=.04+side*shift*extra, width=2.90+extra)
    m.laneLineStds[1:3] = [.045, .045]
    if extra:
      edge = m.laneLines[2 if side>0 else 1]
      edge.y = [y+side*preview*max(0., x-12.)/10.5 for x, y in zip(edge.x, edge.y)]
    if frame >= 54:
      cs.steeringPressed = veto == 'driver'
      if veto == 'uncertain':
        m.laneLineStds[1:3] = [.11, .11]
      if veto == 'weak':
        m.laneLineProbs[1] = .4
    c.desired_curvature = tick(monkeypatch, c, cs, i, m, stale=frame>=54 and veto=='feedback')
    record(c, i)
    ref = c.camry_lane
    out.append((ref.reason, ref.weight, ref.runs))
  assert out[239] == ('lane', 1., 1)
  return out


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('shift', [.04, .13])
def test_both_precise_edges_spread_without_a_first_exit(monkeypatch, side, shift):
  out = crossing(monkeypatch, side, shift=shift)
  assert set(out[240:]) == {('lane', 1., 1)}


@pytest.mark.parametrize('side', [-1., 1.])
@pytest.mark.parametrize('shift,preview', [(.5, 0.), (.35, 0.), (.13, .04)])
def test_one_sided_or_visible_split_still_exits_on_first_crossing(monkeypatch, side, shift, preview):
  out = crossing(monkeypatch, side, shift=shift, preview=preview)
  assert out[269] == ('lane', 1., 1)
  assert out[270][0] == 'changing_width'


@pytest.mark.parametrize('veto', ['driver', 'weak', 'feedback', 'uncertain'])
def test_parallel_paint_never_overrides_evidence(monkeypatch, veto):
  out = crossing(monkeypatch, 1., shift=.13, veto=veto)
  assert out[269] == ('lane', 1., 1)
  assert out[270][0] != 'lane'


@pytest.mark.parametrize('side', [-1., 1.])
def test_precise_spreading_pair_keeps_real_midpoint(monkeypatch, side):
  from openpilot.selfdrive.frogpilot.tests.test_apex_lines import scene
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 18.
  for i in range(310):
    growth = min(.18, .015*max(0, i//5-44))
    m = scene(i, .04 + side*.13*growth, 1)
    for j in (1, 2):
      line = m.laneLines[j]
      line.y = [v+(j-1.5)*growth for v in line.y]
      m.laneLineStds[j] = .045
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if i >= 220:
      assert c.camry_lane.active and c.camry_lane.weight == 1.
      assert not c.camry_lane.following_boundary
  assert c.camry_lane.offset == pytest.approx(.04+side*.13*.18)
