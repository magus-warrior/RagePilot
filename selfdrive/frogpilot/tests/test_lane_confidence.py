import pytest

from openpilot.common.params import Params, ParamKeyType
from openpilot.selfdrive.frogpilot.tests.test_single_line_clearance import scene, step
from openpilot.selfdrive.toad_modeld.path_recovery import LANE_CONFIDENCE_KEY, ModelPathRecovery, confidence_percent


@pytest.mark.parametrize('value', [None, b'', b'59', b'91', b'-1', b'070', b'0.7', b'70%', b'80 ', 0, 70.0, True])
def test_corrupt_preference_uses_original_floor(value):
  assert confidence_percent(value) == 90


def test_confidence_survives_manager_transition(tmp_path):
  p = Params(str(tmp_path))
  for pct in [60, 69, 70, 81, 90]:
    p.put(LANE_CONFIDENCE_KEY, str(pct))
    p.clear_all(ParamKeyType.CLEAR_ON_MANAGER_START)
    assert confidence_percent(p.get(LANE_CONFIDENCE_KEY)) == pct


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('paired', [True, False])
def test_slider_change_resets_evidence_and_keeps_limits(side, paired):
  r, m = ModelPathRecovery(), scene(side)
  if paired:
    m.laneLineProbs[1:3] = [.76, .76]
  else:
    m.laneLineProbs[1 if side == 1 else 2] = .76
  assert not any(step(r, m, i) for i in range(150))
  assert not any(step(r, m, i, confidence_pct=70) for i in range(150, 250))
  out = [step(r, m, i, confidence_pct=70) for i in range(250, 370)]
  assert 0 < side*out[-1]*14**2 <= (.12 if paired else .06) + 1e-9
  assert r.status['lane_confidence_pct'] == 70
  assert step(r, m, 370, confidence_pct=90) == 0.
  assert r.status['lane_confidence_pct'] == 90
  assert not r.status['path_recovery_confirmed']
  assert not any(step(r, m, i, confidence_pct=75) for i in range(371, 455))


@pytest.mark.parametrize('event', ['narrow_edge', 'widening', 'weak', 'steering', 'limit', 'signal', 'junction'])
def test_lower_threshold_keeps_other_checks(event):
  r, m = ModelPathRecovery(), scene()
  for i in range(160):
    value = step(r, m, i, confidence_pct=70)
  assert value > 0
  args = {}
  if event == 'narrow_edge': m.roadEdges[1].y = [1.4]*6
  if event == 'widening': m.laneLines[2].y = [4.5]*6
  if event == 'weak': m.laneLineProbs[1] = .699
  if event == 'steering': args['override'] = True
  if event == 'limit': args['limited'] = True
  if event == 'signal': args['blinker'] = True
  if event == 'junction': args['clearance_allowed'] = False
  assert step(r, m, 160, confidence_pct=70, **args) == 0.


@pytest.mark.parametrize('paired', [False, True])
@pytest.mark.parametrize('side', [-1, 1])
def test_minimum_preference_is_inclusive_but_does_not_accept_a_weaker_line(side, paired):
  r, m = ModelPathRecovery(), scene(side)
  if paired:
    m.laneLineProbs[1:3] = [.60, .60]
  idx = 1 if side > 0 else 2
  m.laneLineProbs[idx] = .60
  for tick in range(210):
    request = step(r, m, tick, confidence_pct=60)
  assert r.status['lane_confidence_pct'] == 60 and request*side > 0.
  m.laneLineProbs[idx] = .599
  assert step(r, m, 210, confidence_pct=60) == 0.
  assert not r.status['path_recovery_confirmed']
