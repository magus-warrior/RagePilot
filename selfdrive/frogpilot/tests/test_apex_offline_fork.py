"""An offline map match alone must not switch Apex away from valid lines."""
import json
from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.controls import controlsd
from openpilot.selfdrive.frogpilot.tests.test_steering_modes import lane, record, setup_mode, tick


def refresh(monkeypatch, c, cue, *, now=12., age=.1, valid=True, onroad=True):
  report = dict(published_at_unix=50.-age, onroad=onroad, junction_inputs_valid=valid, junction=cue)
  monkeypatch.setattr(controlsd, 'time', NS(monotonic=lambda: now, time=lambda: 50.))
  monkeypatch.setattr(controlsd, 'params_memory', NS(get=lambda key: json.dumps(report)))
  c._refresh_camry_junction()


@pytest.mark.parametrize('kind', ['fork_candidate', 'fork'])
def test_map_match_does_not_end_tracking(monkeypatch, kind):
  c, cs = setup_mode('apex')
  for i in range(250):
    if i == 200:
      assert c.camry_lane.active and c.camry_lane.weight == 1.
      refresh(monkeypatch, c, dict(source='offline', kind=kind, distance_m=102, side=None, camera='consistent'))
    c.desired_curvature = tick(monkeypatch, c, cs, i, lane(i//5, offset=.08, width=3.4))
    record(c, i)
    if i >= 200:
      assert c.camry_lane.active and c.camry_lane.weight == 1. and c.camry_lane.runs == 1
  assert c.no_junction_until == pytest.approx(13.4)


@pytest.mark.parametrize('mode', ['pulse', 'solo', 'carrot'])
def test_offline_fork_preserves_other_modes(monkeypatch, mode):
  c, _ = setup_mode('apex')
  c.LaC.mode = mode
  refresh(monkeypatch, c, dict(source='offline', kind='fork', distance_m=76, side=None, camera='consistent'))
  assert c.no_junction_until == 0.


@pytest.mark.parametrize('change', [dict(source='route'), dict(kind='merge'), dict(kind='exit'),
                                    dict(source='unknown'), dict(side='right'), dict(distance_m=-1)])
@pytest.mark.parametrize('kind', ['fork_candidate', 'fork'])
def test_only_directionless_offline_forks_are_advisory(monkeypatch, kind, change):
  c, _ = setup_mode('apex')
  cue = dict(source='offline', kind=kind, distance_m=76, side=None, camera='consistent')
  refresh(monkeypatch, c, {**cue, **change})
  assert c.no_junction_until == 0.


@pytest.mark.parametrize('fields', [dict(valid=False), dict(onroad=False), dict(age=-.01), dict(age=1.5)])
def test_map_match_never_grants_clearance_from_invalid_report(monkeypatch, fields):
  c, _ = setup_mode('apex')
  refresh(monkeypatch, c, dict(source='offline', kind='fork', distance_m=76, side=None, camera='consistent'), **fields)
  assert c.no_junction_until == 0.


@pytest.mark.parametrize('side', [1, 2])
def test_real_split_still_exits_on_first_frame(monkeypatch, side):
  c, cs = setup_mode('apex')
  for i in range(200):
    c.desired_curvature = tick(monkeypatch, c, cs, i, lane(i//5, offset=.08, width=3.4))
    record(c, i)
  assert c.camry_lane.active
  refresh(monkeypatch, c, dict(source='offline', kind='fork', distance_m=76, side=None, camera='consistent'))
  m = lane(40, offset=.08, width=3.4)
  outgoing = m.laneLines[side]
  outgoing.y = [y + (1 if side == 2 else -1)*.025*x for x, y in zip(outgoing.x, outgoing.y)]
  tick(monkeypatch, c, cs, 200, m)
  assert not c.camry_lane.active and not c.camry_lane.holding
