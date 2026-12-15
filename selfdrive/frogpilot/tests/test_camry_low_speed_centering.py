"""Ordinary-lane corrections during brief intervals of matched Camry steering."""
import pytest

from openpilot.selfdrive.frogpilot.tests.test_camry_v20 import paired_step
from openpilot.selfdrive.frogpilot.tests.test_starpilot_path_recovery import model, strong_step
from openpilot.selfdrive.toad_modeld.path_recovery import ModelPathRecovery


@pytest.mark.parametrize("speed", [5., 6., 9., 12., 15., 25., 35.])
@pytest.mark.parametrize("side", [-1, 1])
def test_confirmed_offset_initial_response(side, speed):
  r, m = ModelPathRecovery(), model(offset=.32*side, path_bias=-.29*side)
  out = [side*paired_step(r, m, i, speed=speed) for i in range(125)]
  normal = .01 * min(.0003, .045/speed**2)
  initial = .01 * min(.0006, .045/speed**2)
  assert out[:35] == [0.] * 35
  assert out[35] == pytest.approx(normal)
  assert out[36] - out[35] == pytest.approx(initial)
  for before, after in zip(out, out[1:]):
    assert 0. <= after <= min(.0015, .12/speed**2) + 1e-12
    assert 0. <= after-before <= initial + 1e-12
    if after > .00005 + 1e-12 or speed >= 15.:
      assert after-before <= normal + 1e-12
  assert out[-1] <= 90 * normal + .000025 + 1e-12


@pytest.mark.parametrize("side", [-1, 1])
def test_brief_returns_do_not_store_a_command_across_a_pause(side):
  r, m = ModelPathRecovery(), model(offset=.32*side, path_bias=-.28*side)
  for i in range(80):
    before = paired_step(r, m, i, speed=6.)
  assert before*side > .00005
  assert paired_step(r, m, 80, speed=6., blocked=True) == 0.
  assert 0. < side*paired_step(r, m, 81, speed=6.) <= .000003001
  assert paired_step(r, m, 82, speed=6., blocked=True) == 0.
  assert all(paired_step(r, m, i, speed=6.) == 0. for i in (83, 84))
  assert side*paired_step(r, m, 85, speed=6.) == pytest.approx(.000003)


@pytest.mark.parametrize("case", ["clearance", "inexact", "paired_only", "closing", "small_bias", "weak"])
def test_keep_normal_rate_without_complete_support(case):
  r = ModelPathRecovery()
  m = model(offset=.32, path_bias=-.10 if case == "small_bias" else -.29,
            slope=-.016 if case == "closing" else 0.)
  if case == "weak":
    m.laneLineProbs[1] = .8
  step = strong_step if case == "paired_only" else paired_step
  kw = {"error": 1} if case == "inexact" else {}
  out = [step(r, m, i, speed=6., clearance_allowed=case != "clearance", **kw) for i in range(125)]
  assert max(out) > 0.
  assert max(y-x for x, y in zip(out, out[1:])) <= .000003001


@pytest.mark.parametrize("veto", [dict(override=True), dict(blinker=True), dict(active=False),
                                   dict(valid=False), dict(blocked=True), dict(model_time=9.), dict(enabled=False)])
def test_no_residual_correction_on_interruption(veto):
  r, m = ModelPathRecovery(), model(offset=-.32, path_bias=.29)
  for i in range(44):
    before = paired_step(r, m, i, speed=6.)
  assert before < -9*.000003
  assert paired_step(r, m, 44, speed=6., **veto) == 0.
  assert r.recovery.trim == 0.


@pytest.mark.parametrize("side", [-1, 1])
def test_camry_short_burst_and_release(side):
  from types import SimpleNamespace
  from openpilot.selfdrive.frogpilot.tests.test_frogpilot_camry_steering import controller

  # A 160 ms interval of exact returns at 14 mph, followed by a mismatch.
  # Compare the request at fixed wheel angle with the ordinary ramp.
  r, m = ModelPathRecovery(), model(offset=.35*side, path_bias=-.38*side)
  cs = SimpleNamespace(vEgo=6.35, steeringAngleDeg=0., steeringPressed=False, steeringTorque=0.)
  vm = SimpleNamespace(calc_curvature=lambda angle, speed, roll: 0.)
  params = SimpleNamespace(angleOffsetDeg=0., roll=0.)
  normal, current = controller(), controller()
  for i in range(52):
    blocked = i == 51
    trim = paired_step(r, m, i, speed=cs.vEgo, blocked=blocked)
    base = 0. if blocked else side*max(0, i-34)*.000003
    old = normal.update(True, cs, vm, params, blocked, base, False, .22, None, None, None)[0]
    new = current.update(True, cs, vm, params, blocked, trim, False, .22, None, None, None)[0]
    assert abs(new-old) < .004
    if i == 50:
      assert side*trim > side*base > 0.
      assert side*new < side*old < 0.
    if blocked:
      assert trim == 0.
