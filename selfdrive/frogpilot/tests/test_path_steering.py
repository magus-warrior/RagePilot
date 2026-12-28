import math

import numpy as np
import pytest

from cereal import log
from openpilot.selfdrive.frogpilot.diagnostics import road_geometry, steering_comparison
from openpilot.selfdrive.toad_modeld.action import action_from_outputs, convert_action, convert_plan_action, update_steering_preview
from openpilot.selfdrive.toad_modeld.constants import ModelConstants


def outputs():
  t = np.asarray(ModelConstants.T_IDXS)
  plan = np.zeros((33, 15))
  plan[:, 0], plan[:, 2], plan[:, 3] = 10*t, -.1*t, 10
  plan[:, 11], plan[:, 14] = .02*t, .02
  return dict(plan=plan[None], action=np.array([[-1., -.8]]))


@pytest.mark.parametrize("speed", [0., .3, .31, 1., 10., 30.])
def test_same_path_independent_of_steering_head(speed):
  out = outputs()
  args = (speed, (.495, .6), .001, .25)
  legacy = action_from_outputs(dict(plan=out["plan"]), *args)
  assert legacy == convert_plan_action(out["plan"][0], speed, .495, .6, .001, .25)
  for raw in (-2., 0., 2., math.nan):
    out["action"][0, 0] = raw
    result = action_from_outputs(out, *args)
    assert result[0] == legacy[0]
    assert result[1:] == convert_action([0., -.8], speed, .001, .25)[1:]


def test_invalid_plan_cannot_select_direct_steering():
  out = outputs()
  out['plan'][0, 0, 11] = math.nan
  with pytest.raises(ValueError):
    action_from_outputs(out, 10., (.495, .6))


@pytest.mark.parametrize("raw", [-1., 0., 1.])
def test_preview_round_trip(raw):
  out = outputs()
  out["action"][0, 0] = raw
  previous = 0.
  for _ in range(3):
    model = log.ModelDataV2.new_message()
    k = update_steering_preview(model, out, 10., previous)
    assert k == convert_action([raw, -.8], 10., previous)[0]
    previous = k
    with log.ModelDataV2.from_bytes(model.to_bytes()) as received:
      x, y, z = road_geometry(received)['steering_preview']
      assert x == 15. and z == pytest.approx(-.15)
      assert 2*y/(x*x+y*y) == pytest.approx(k)
      assert received.action.desiredCurvature == 0.
      assert steering_comparison(received) == dict(frame=0, path=0., direct=round(k, 8))


def test_missing_preview():
  out = outputs()
  for speed, raw in [(0., 1.), (10., math.nan), (1., 30.), (10., None), (10., 1.)]:
    model = log.ModelDataV2.new_message()
    if raw is None:
      out.pop("action")
    else:
      out["action"] = [[raw, 0.]]
    if speed == 10. and raw == 1.:
      out["plan"][0, :, 0] = 0.
    update_steering_preview(model, out, speed, .001)
    assert road_geometry(model)['steering_preview'] is None


def test_short_plan_logs_comparison_without_drawing_a_dot():
  out = outputs()
  out["plan"][0, :, 0] *= .1
  model = log.ModelDataV2.new_message()
  model.frameId = 42
  assert steering_comparison(model) is None
  update_steering_preview(model, out, 5., 0.)
  assert road_geometry(model)["steering_preview"] is None
  assert steering_comparison(model)["frame"] == 42
  assert steering_comparison(model)["direct"] < 0.
