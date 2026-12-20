import numpy as np
import pytest
from openpilot.selfdrive.frogpilot.tests.test_starpilot_controls import controls_setup, update
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.toad_modeld.artifact import MODELS

@pytest.mark.parametrize("seconds,sign,expected", [(0,False,False),(9,False,True),(0,True,True)])
def test_standstill_obeys_predicted_stop_setting(tmp_path, seconds, sign, expected):
  ctx, parent, _, sm, toggles, nav = controls_setup(tmp_path, speed=0., force=False)
  toggles.conditional_model_stop_time = seconds
  sm["carState"].standstill = True
  ctx.starpilot_vcruise.stop_sign_confirmed = sign
  sm["modelV2"].position.x = np.minimum(np.asarray(ModelConstants.T_IDXS), 1.).tolist()
  update(ctx, parent, sm, toggles, nav, 0., 100.)
  assert ctx.starpilot_cem.experimental_mode is expected


@pytest.mark.parametrize("after_stop", [False, True])
def test_short_rolling_plan_on_open_road_or_after_green(tmp_path, monkeypatch, after_stop):
  from types import SimpleNamespace
  from openpilot.selfdrive.toad_modeld.starpilot_controls import conditional_experimental_mode as cem

  # Speed and endpoint from the 12:02:27 South Carolina entry. The intermediate
  # trajectory is synthetic because that clip only stores the endpoint.
  speed = 41.6 / 2.23694
  ctx, parent, _, sm, toggles, nav = controls_setup(tmp_path, speed=speed, force=False)
  clock = [100.]
  monkeypatch.setattr(cem, 'time', SimpleNamespace(monotonic=lambda: clock[0]))
  t = np.asarray(ModelConstants.T_IDXS)
  model = sm['modelV2']
  if after_stop:
    model.velocity.x = np.maximum(speed - 2. * t, 0.).tolist()
    elapsed = np.minimum(t, speed / 2.)
    model.position.x = (speed * elapsed - elapsed**2).tolist()
    for _ in range(80):
      clock[0] += .05
      update(ctx, parent, sm, toggles, nav, speed, clock[0])
    assert ctx.starpilot_cem.experimental_mode

  decel = 2. * (speed * t[-1] - 161.5) / t[-1]**2
  model.velocity.x = (speed - decel * t).tolist()
  model.position.x = (speed * t - .5 * decel * t**2).tolist()
  model.action.desiredAcceleration = -.06
  for _ in range(120):
    clock[0] += .05
    update(ctx, parent, sm, toggles, nav, speed, clock[0])
    if not after_stop:
      assert not ctx.starpilot_cem.experimental_mode
  assert not ctx.starpilot_cem.stop_light_detected
  assert not ctx.starpilot_cem.experimental_mode


@pytest.mark.parametrize("forecast,expected", [("rolling", False), ("stopping", True)])
def test_moving_short_path_distinguishes_recovery_from_stop(tmp_path, forecast, expected):
  ctx, parent, _, sm, toggles, nav = controls_setup(tmp_path, speed=8., force=False)
  t = np.asarray(ModelConstants.T_IDXS)
  v = np.interp(t, [0., 3., 7., 10.], [8., 3., 5.5, 6.]) if forecast == "rolling" else np.maximum(8. - .85*t, 0.)
  x = np.r_[0., np.cumsum(.5 * (v[1:] + v[:-1]) * np.diff(t))]
  assert x[-1] < 8. * toggles.conditional_model_stop_time - ctx.starpilot_cem.STOP_LIGHT_ON_MARGIN
  model = sm["modelV2"]
  model.position.x = x.tolist()
  model.velocity.x = v.tolist()
  model.action.desiredAcceleration = -.8
  for frame in range(80):
    update(ctx, parent, sm, toggles, nav, 8., 100. + frame * .05)
  assert ctx.starpilot_cem.stop_light_detected is expected
  assert ctx.starpilot_cem.experimental_mode is expected


@pytest.mark.parametrize("explicit_stop,expected", [(False, False), (True, True)])
def test_highway_slowdown_that_levels_off(tmp_path, explicit_stop, expected):
  ctx, parent, _, sm, toggles, nav = controls_setup(tmp_path, speed=21.6, force=False)
  toggles.model = "toad-south-carolina"
  toggles.model_version = MODELS[toggles.model]["version"]
  t = np.asarray(ModelConstants.T_IDXS)
  v = np.interp(t, [0., 5., 10.], [21.6, 16.7, 16.7])
  model = sm["modelV2"]
  model.velocity.x = v.tolist()
  model.position.x = np.r_[0., np.cumsum(np.diff(t) * (v[1:] + v[:-1]) / 2.)].tolist()
  model.action.desiredAcceleration = -.7
  model.action.shouldStop = explicit_stop
  for frame in range(80):
    update(ctx, parent, sm, toggles, nav, 21.6, 100. + frame * .05)
  assert ctx.starpilot_cem.stop_light_detected is expected
  assert ctx.starpilot_cem.experimental_mode is expected
