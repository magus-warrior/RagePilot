"""Response to a model turn toward the nearer line in a confirmed ordinary lane."""
from dataclasses import replace

import pytest

from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import model
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery, Observation, PathRecovery


def sample(i, side=1, **changes):
  obs = Observation(now=10.005 + i*.01, model_time=10. + i//5*.05, frame=i//5, speed=15.,
                    curvature=-side*.05/225., lane_offset=side*.18, lane_width=3.2, path_bias=-side*.22,
                    confidence=.95, midpoint=True, path_consistent=True, track_lane=True, verified_frame=True)
  return replace(obs, **changes)


@pytest.mark.parametrize('side', [-1, 1])
def test_confirmed_outward_turn_starts_earlier_and_rejoins_ordinary_ramp(side):
  r = ModelPathRecovery()
  m = model(offset=side*.18, path_bias=-side*.22)
  normal = PathRecovery(60)
  base = -side*.05/225.
  for i in range(340):
    wanted = paired_step(r, m, i, curvature=base, lane_first=True, confidence_pct=60)
    trim = side*(wanted-base)*225.
    reference = side*normal.update(sample(i, side, curvature=0.))[0]*225.
    advance = r.recovery.midpoint_advance*225.
    assert 0. <= advance <= .06
    assert trim == pytest.approx(reference + advance)
    if i < 35:
      assert trim == 0.
    if i == 35:
      assert trim == pytest.approx(.00045)
    if i == 80:
      assert trim > .05 > reference
      assert r.status['centering_midpoint_check']['advance_mps2'] == pytest.approx(advance)
    if i == 115:
      assert trim == pytest.approx(.06)
    if i >= 160:
      assert advance == 0.
  assert trim == pytest.approx(PathRecovery.MAX_LAT_ACCEL)


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['road_turn', 'inward', 'closing', 'recovering_path', 'crossing', 'wrong_side', 'near_center',
                                  'weak', 'unverified', 'wide', 'outside', 'paced', 'slow', 'freeway', 'bend', 'long_tick'])
def test_extra_rise_requires_an_outward_turn_and_current_evidence(case, side):
  r = PathRecovery(60)
  changes = {
    'road_turn': dict(lane_curvature=-side*.08/225.), 'inward': dict(curvature=side*.05/225.),
    'closing': dict(lane_slope=-side*.003), 'recovering_path': dict(path_bias=-side*.16),
    'crossing': dict(path_consistent=False), 'wrong_side': dict(path_bias=side*.22),
    'near_center': dict(lane_offset=side*.12), 'weak': dict(confidence=.89),
    'unverified': dict(verified_frame=False), 'wide': dict(lane_width=3.75), 'outside': dict(outside_margin=.0002),
    'slow': dict(speed=11.9), 'freeway': dict(speed=22.), 'bend': dict(curvature=-side*.0025, lane_curvature=-side*.0025),
    'long_tick': dict(now=10.625),
  }
  for i in range(61):
    obs = sample(i, side, **(changes.get(case, {}) if case != 'long_tick' or i == 60 else {}))
    if i < 60 and case in ('unverified', 'long_tick'):
      obs = replace(obs, curvature=0., verified_frame=True)
    if case == 'paced' and r.confirmed:
      r.city_paced = True
    r.update(obs)
    assert r.midpoint_advance == 0.


@pytest.mark.parametrize('side', [-1, 1])
def test_nearer_curve_bounds_the_quicker_rise(side):
  r = PathRecovery(60)
  steps = []
  for i in range(100):
    before = side*r.trim*225.
    trim, _ = r.update(sample(i, side, lane_curvature=-side*.02/225.))
    after = trim*side*225.
    if i >= 50 and after-before > .000451:
      assert after <= .03 + 1.e-10
      steps.append(i)
  assert steps and r.midpoint_advance > 0.


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['press', 'lane_change', 'signal', 'inactive', 'pause', 'invalid', 'jump', 'sign', 'heading'])
def test_no_advance_survives_interruption_or_delays_release(side, case):
  r = PathRecovery(60)
  for i in range(80):
    r.update(sample(i, side))
  before = r.trim*side
  assert r.midpoint_advance > 0.
  changes = {'press': dict(override=True), 'lane_change': dict(lane_change=True), 'signal': dict(blinker=True),
             'inactive': dict(active=False), 'pause': dict(evidence_only=True), 'invalid': dict(geometry_valid=False),
             'jump': dict(lane_width=3.4), 'sign': dict(lane_offset=-side*.2, path_bias=side*.22),
             'heading': dict(lane_slope=-side*.01)}
  trim, _ = r.update(sample(80, side, **changes[case]))
  assert r.midpoint_advance == 0.
  if case == 'heading':
    assert before-side*trim == pytest.approx(.00135/225.)
  else:
    assert trim == 0.


@pytest.mark.parametrize('side', [-1, 1])
@pytest.mark.parametrize('case', ['below_floor', 'stale', 'blind', 'gas', 'blocked', 'invalid_return', 'driver', 'unmatched'])
def test_losing_midpoint_eligibility_discards_the_advance(case, side):
  r = ModelPathRecovery()
  m = model(offset=side*.18, path_bias=-side*.22)
  base = -side*.05/225.
  args = dict(curvature=base, lane_first=True, confidence_pct=60)
  for i in range(80):
    paired_step(r, m, i, **args)
  assert r.recovery.midpoint_advance > 0.
  if case == 'below_floor':
    m.laneLineProbs[1] = .59
  changes = {'stale': dict(model_time=10.), 'blind': dict(clearance_allowed=False), 'gas': dict(lane_first=False),
             'blocked': dict(blocked=True), 'invalid_return': dict(valid=False), 'driver': dict(override=True), 'unmatched': dict(error=80)}
  wanted = paired_step(r, m, 80, **{**args, **changes.get(case, {})})
  if case == 'gas':
    # Gas selects path guidance. The normal first step can start from zero.
    assert not r.recovery.midpoint
    assert side*(wanted-base)*225. == pytest.approx(.00045)
  else:
    assert wanted == base
  assert r.recovery.midpoint_advance == 0.
  assert abs(paired_step(r, m, 81, **args) - base)*225. <= .000451
