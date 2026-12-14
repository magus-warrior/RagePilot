"""Camry port of commaai/openpilot 4f3eb3f8, selfdrive/test/longitudinal_maneuvers.
Copyright (c) 2018, Comma.ai, Inc. See the repository LICENSE.
"""
import pytest

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE
from .maneuver import Maneuver


def create_maneuvers(kwargs):
  maneuvers = [
    Maneuver(
      'approach stopped car at 25m/s, initial distance: 120m',
      duration=20.,
      initial_speed=25.,
      lead_relevancy=True,
      initial_distance_lead=120.,
      speed_lead_values=[30., 0.],
      breakpoints=[0., 1.],
      **kwargs,
    ),
    Maneuver(
      'approach stopped car at 20m/s, initial distance 90m',
      duration=20.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=90.,
      speed_lead_values=[20., 0.],
      breakpoints=[0., 1.],
      **kwargs,
    ),
    Maneuver(
      'steady state following a car at 20m/s, then lead decel to 0mph at 1m/s^2',
      duration=50.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=35.,
      speed_lead_values=[20., 20., 0.],
      breakpoints=[0., 15., 35.0],
      **kwargs,
    ),
    Maneuver(
      'steady state following a car at 20m/s, then lead decel to 0mph at 2m/s^2',
      duration=50.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=35.,
      speed_lead_values=[20., 20., 0.],
      breakpoints=[0., 15., 25.0],
      **kwargs,
    ),
    Maneuver(
      'steady state following a car at 20m/s, then lead decel to 0mph at 3m/s^2',
      duration=50.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=35.,
      speed_lead_values=[20., 20., 0.],
      breakpoints=[0., 15., 21.66],
      **kwargs,
    ),
    Maneuver(
      'steady state following a car at 20m/s, then lead decel to 0mph at 3+m/s^2',
      duration=40.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=35.,
      speed_lead_values=[20., 20., 0.],
      prob_lead_values=[0., 1., 1.],
      cruise_values=[20., 20., 20.],
      breakpoints=[2., 2.01, 8.8],
      **kwargs,
    ),
    Maneuver(
      "approach stopped car at 20m/s, with prob_lead_values",
      duration=30.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=120.,
      speed_lead_values=[0.0, 0., 0.],
      prob_lead_values=[0.0, 0., 1.],
      cruise_values=[20., 20., 20.],
      breakpoints=[0.0, 2., 2.01],
      **kwargs,
    ),
    Maneuver(
      "approach slower cut-in car at 20m/s",
      duration=20.,
      initial_speed=20.,
      lead_relevancy=True,
      initial_distance_lead=50.,
      speed_lead_values=[15., 15.],
      breakpoints=[1., 11.],
      only_lead2=True,
      **kwargs,
    ),
    Maneuver(
      "stay stopped behind radar override lead",
      duration=20.,
      initial_speed=0.,
      lead_relevancy=True,
      initial_distance_lead=10.,
      speed_lead_values=[0., 0.],
      prob_lead_values=[0., 0.],
      breakpoints=[1., 11.],
      only_radar=True,
      **kwargs,
    ),
    Maneuver(
      "NaN recovery",
      duration=30.,
      initial_speed=15.,
      lead_relevancy=True,
      initial_distance_lead=60.,
      speed_lead_values=[0., 0., 0.0],
      breakpoints=[1., 1.01, 11.],
      cruise_values=[float("nan"), 15., 15.],
      **kwargs,
    ),
    Maneuver(
      'cruising at 25 m/s while disabled',
      duration=20.,
      initial_speed=25.,
      lead_relevancy=False,
      enabled=False,
      **kwargs,
    ),
  ]
  if not kwargs['force_decel']:
    # controls relies on planner commanding to move for stock-ACC resume spamming
    maneuvers.append(Maneuver(
      "resume from a stop",
      duration=20.,
      initial_speed=0.,
      lead_relevancy=True,
      initial_distance_lead=STOP_DISTANCE,
      speed_lead_values=[0., 0., 7.],
      breakpoints=[1., 10., 15.],
      ensure_start=True,
      **kwargs,
    ))
  return maneuvers


def create_approach_stopped_adv_maneuvers(kwargs):
  return [
    Maneuver(
      f"approaching stopped lead that doesn't go ({v0:g}m/s from {d0:g}m), "
      + ("radar only" if model_a is None else f"model wrongly predicts +{model_a:g}m/s^2"),
      duration=duration,
      initial_speed=v0,
      lead_relevancy=True,
      initial_distance_lead=d0,
      speed_lead_values=[0., 0.],
      breakpoints=[0., duration],
      model_speed_lead_values=None if model_a is None else [0., model_a * (duration + 15.)],
      model_breakpoints=[0., duration + 15.],
      only_radar=model_a is None,
      **kwargs,
    )
    for v0, d0, duration in ((30., 200., 25.), (15., 70., 20.), (8., 25., 18.))
    for model_a in (None, 1., 2., 4.)
  ]


def create_stopped_adv_maneuvers(kwargs):
  return [
    Maneuver(
      f"stopped behind a lead that doesn't go ({d0:g}m), "
      + ("radar only" if model_a is None else f"model wrongly predicts +{model_a:g}m/s^2"),
      duration=20.,
      initial_speed=0.,
      lead_relevancy=True,
      initial_distance_lead=d0,
      speed_lead_values=[0., 0.],
      breakpoints=[0., 20.],
      model_speed_lead_values=None if model_a is None else [0., model_a * 35.],
      model_breakpoints=[0., 35.],
      only_radar=model_a is None,
      **kwargs,
    )
    for d0 in (STOP_DISTANCE, 4.)
    for model_a in (None, 1., 2., 4.)
  ]


def create_hard_braking_adv_maneuvers(kwargs):
  cases = [(v0, d0, decel) for v0, d0 in ((10., 20.), (20., 35.), (30., 50.)) for decel in (2., 3., 3.5)]
  cases.append((30., 80., 5.))
  return [
    Maneuver(
      f"steady following ({v0:g}m/s) then lead brakes hard (-{decel:g}m/s^2), "
      + ("radar only" if model_a is None else f"model wrongly predicts {model_a:+g}m/s^2"),
      duration=15. + v0 / decel + 10.,
      initial_speed=v0,
      cruise_values=[v0, v0, v0],
      lead_relevancy=True,
      initial_distance_lead=d0,
      speed_lead_values=[v0, v0, 0.],
      breakpoints=[0., 15., 15. + v0 / decel],
      model_speed_lead_values=None if model_a is None else [v0, v0, v0 + model_a * (v0 / decel + 25.)],
      model_breakpoints=[0., 15., 15. + v0 / decel + 25.],
      only_radar=model_a is None,
      **kwargs,
    )
    for v0, d0, decel in cases
    for model_a in (None, 0., 2.)
  ]


def create_approach_slower_adv_maneuvers(kwargs):
  return [
    Maneuver(
      f"approaching slower lead ({v0:g}m/s to {v_lead:g}m/s from {d0:g}m), "
      + ("radar only" if model_a is None else f"model wrongly predicts +{model_a:g}m/s^2"),
      duration=40.,
      initial_speed=v0,
      cruise_values=[v0, v0],
      lead_relevancy=True,
      initial_distance_lead=d0,
      speed_lead_values=[v_lead, v_lead],
      breakpoints=[0., 40.],
      model_speed_lead_values=None if model_a is None else [v_lead, v_lead + model_a * 55.],
      model_breakpoints=[0., 55.],
      only_radar=model_a is None,
      **kwargs,
    )
    for v0, v_lead, d0 in ((30., 15., 100.), (25., 10., 80.), (20., 10., 60.))
    for model_a in (None, 1., 2., 4.)
  ]


def create_cutin_adv_maneuvers(kwargs):
  return [
    Maneuver(
      f"slower cut-in ({v0:g}m/s to {v_lead:g}m/s at {d0:g}m), "
      + ("radar only" if model_a is None else f"model wrongly predicts +{model_a:g}m/s^2"),
      duration=40.,
      initial_speed=v0,
      cruise_values=[v0, v0],
      lead_relevancy=True,
      initial_distance_lead=d0,
      speed_lead_values=[v_lead, v_lead],
      breakpoints=[0., 40.],
      model_speed_lead_values=None if model_a is None else [v_lead, v_lead + model_a * 55.],
      model_breakpoints=[0., 55.],
      only_radar=model_a is None,
      **kwargs,
    )
    for v0, v_lead, d0 in ((10., 5., 12.), (20., 15., 21.), (30., 25., 30.))
    for model_a in (None, 1., 2., 4.)
  ]


def create_adv_maneuvers(kwargs):
  return (
    create_approach_stopped_adv_maneuvers(kwargs)
    + create_stopped_adv_maneuvers(kwargs)
    + create_hard_braking_adv_maneuvers(kwargs)
    + create_approach_slower_adv_maneuvers(kwargs)
    + create_cutin_adv_maneuvers(kwargs)
  )


def all_cases():
  for force in (False, True):
    yield from create_maneuvers({"force_decel": force})
  for personality in ("aggressive", "standard", "relaxed"):
    yield from create_adv_maneuvers({"personality": personality})


@pytest.mark.parametrize("scenario", all_cases(), ids=lambda m: m.name)
def test_maneuver(tmp_path, scenario):
  result = scenario.evaluate(tmp_path)
  assert result.min_gap >= .4, result
  if scenario.force_decel:
    assert result.final_speed <= .1 or result.final_accel <= -.04, result
  if scenario.ensure_start:
    assert result.max_wait <= .5 and result.final_speed > 1., result
