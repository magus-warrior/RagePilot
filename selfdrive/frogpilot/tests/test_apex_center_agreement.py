"""A disputed half-width cannot keep full control on the strength of paint alone."""
import pytest
from openpilot.selfdrive.controls.lib.ragepilot_camry import LowSpeedApex
from openpilot.selfdrive.frogpilot.tests.test_apex_memory import road
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import (
  record,
  setup_mode,
  tick,
)


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('case', ['opposite', 'common', 'through'])
def test_two_possible_centers(monkeypatch, side, case):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  lane = c.camry_lane
  sign = 1 if side == 2 else -1
  prior_weight = 0.
  for f in range(108):
    if f < 70:
      m = road(f, side, offset=0., width=2.8, out=min(.6, .04*max(0, f-39)))
    elif case == 'through':
      m = road(f, side, offset=0., width=2.8, out=.8)
    else:
      m = road(f, side, offset=sign*(.08 if case == 'opposite' else .43), width=3.6)
    for i in range(f*5, f*5+5):
      c.desired_curvature = tick(monkeypatch, c, cs, i, m)
      record(c, i)
      if f == 69:
        assert lane.active and lane.weight == 1.
      if 70 <= f < 89:
        assert lane.active and not lane.holding
        if case == 'through':
          assert lane.weight == 1. and abs(lane.offset) < .01
        else:
          assert 0. < lane.weight < 1.
          assert lane.goal == pytest.approx(lane.weight*lane.lane_goal)
          if i % 5 == 0:
            assert 0. <= prior_weight-lane.weight <= .100001
          else:
            assert lane.weight == prior_weight
      prior_weight = lane.weight
  if case != 'through':
    assert lane.active and lane.weight == 1. and not lane.lines.side
    assert sign*lane.offset > 0.


@pytest.mark.parametrize('side', [1, 2])
def test_override_ends_conflict_blend(monkeypatch, side):
  monkeypatch.setenv('RAGEPILOT_APEX_OBSERVER', 'uni')
  c, cs = setup_mode('apex')
  cs.vEgo = 20.
  a = c.camry_lane
  for i in range(376):
    f = i//5
    m = (road(f, side, offset=0., width=2.8, out=min(.6, .04*max(0, f-39))) if f < 70
         else road(f, side, offset=.08 if side == 2 else -.08, width=3.6))
    cs.steeringPressed = i == 375
    c.desired_curvature = tick(monkeypatch, c, cs, i, m)
    record(c, i)
    if i == 374:
      assert a.active and 0. < a.weight < 1.
  assert not a.active and not a.holding and c.desired_curvature == m.action.desiredCurvature


@pytest.mark.parametrize('side', [1, 2])
@pytest.mark.parametrize('toward_old', [False, True])
def test_fade_never_adds_a_stronger_correction_to_a_disputed_half_width(side, toward_old):
  lane = LowSpeedApex(observer=True)
  sign = 1. if side == 1 else -1.
  m = road(21, side, width=3.6, offset=0.)
  m.action.desiredCurvature = sign*(.9 if toward_old else .5)/27.**2
  lane.active, lane.weight, lane.hysteresis = True, 1., None
  lane.ramped, lane.prior, lane.goal, lane.offset = 1., sign*.7/27.**2, sign*.7, sign*.34
  lane.memory.trust, lane.memory.position_support, lane.memory.left_out = 1., .2, side-1
  assert lane._acquire(m, 27., 1.05) == 'lane'
  assert lane.weight == pytest.approx(1. if toward_old else .9)
  assert sign*lane.goal <= .7
