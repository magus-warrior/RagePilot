from types import SimpleNamespace as NS

import pytest
from cereal import messaging

from openpilot.selfdrive.frogpilot.navigation.junctions import Junctions, RoadGraph, SCALE, route_hint


def point(north, east=0):
  return north / SCALE, east / SCALE


def graph(*extras):
  return RoadGraph(point(0), [[point(0), point(50), point(100), point(200)], *extras])


def test_shared_node_only_and_unique_heading():
  fork = [point(100), point(200, 25)]
  g = graph(fork, fork)
  assert g.fork(point(20), 359., 100.) == pytest.approx(80.)
  assert g.fork(point(20), 180., 100.) is None
  assert g.fork(point(20), 0., 70.) is None
  assert graph([point(50, -10), point(150, 10)]).fork(point(20), 0., 100.) is None
  assert graph(fork, [point(0, 3), point(150, 3)]).fork(point(20), 0., 100.) is None
  assert graph([point(100), point(100, 40)]).fork(point(20), 0., 100.) is None


@pytest.mark.parametrize('kind,modifier,expected', [('off ramp', 'slight right', 'right'), ('fork', 'left', 'left'),
                                                    ('merge', 'straight', None), ('exit', 'sharp_left', 'left')])
def test_route_maneuver(kind, modifier, expected):
  nav = messaging.new_message('navInstruction').navInstruction
  nav.maneuverType, nav.maneuverModifier, nav.maneuverDistance = kind, modifier, 80.
  assert route_hint(nav, 10.)['side'] == expected
  for distance in (0., -1., 110., float('nan')):
    nav.maneuverDistance = distance
    assert route_hint(nav, 10.) is None


class Snapshot(dict):
  def __init__(self):
    super().__init__((k, getattr(messaging.new_message(k), k)) for k in ('navInstruction', 'liveLocationKalman', 'modelV2'))
    self.alive = dict.fromkeys(self, True)
    self.valid = dict.fromkeys(self, True)
    self.logMonoTime = dict.fromkeys(self, 10_000_000_000)
    loc = self['liveLocationKalman']
    loc.status, loc.gpsOK = 'valid', True
    loc.positionGeodetic.valid = loc.calibratedOrientationNED.valid = True
    loc.positionGeodetic.value = [*point(20), 0.]
    loc.calibratedOrientationNED.value = [0., 0., 0.]
    nav = self['navInstruction']
    nav.maneuverType, nav.maneuverModifier, nav.maneuverDistance = 'fork', 'right', 65.


def test_fresh_route_wins_and_offline_never_guesses_a_direction():
  sm, junctions = Snapshot(), Junctions()
  cs = NS(canValid=True, vEgo=10., standstill=False)
  junctions.graph = graph([point(100), point(200, 25)])
  assert junctions.update(sm, cs, 10.)['side'] == 'right'
  sm.logMonoTime['navInstruction'] = 8_000_000_000
  assert junctions.update(sm, cs, 10.) is None
  loc = sm['liveLocationKalman']
  loc.positionGeodetic.value = [*point(30), 0.]
  sm.logMonoTime['liveLocationKalman'] = 11_000_000_000
  assert junctions.update(sm, cs, 11.) == dict(source='offline', kind='fork_candidate', side=None, distance_m=70, camera='stale')
  assert junctions.update(sm, cs, 12.) is None
  sm.logMonoTime = dict.fromkeys(sm, 12_000_000_000)
  loc.gpsOK = False
  assert junctions.update(sm, cs, 12.) is None
  loc.gpsOK, cs.standstill = True, True
  assert junctions.update(sm, cs, 12.) is None
  cs.standstill = False
  sm['navInstruction'].maneuverType = 'arrive'
  assert junctions.update(sm, cs, 12.) is None


def test_offline_fork_entry_retention_and_veto(monkeypatch):
  import json
  from openpilot.selfdrive.toad_modeld.single_line_clearance import clear_junction_until
  sm, detector = Snapshot(), Junctions()
  sm.valid['navInstruction'] = False
  cs = NS(canValid=True, vEgo=25., standstill=False)
  distances = iter([241., 216., 192., 167., 142., 123., None, 80., 54., 29.])
  monkeypatch.setattr(detector, 'offline', lambda *args: next(distances))
  kinds = []
  for tick in range(10):
    now = 10.+tick
    sm.logMonoTime['liveLocationKalman'] = int(now*1e9) - 1_000_000
    cue = detector.update(sm, cs, now)
    kinds.append(cue and cue['kind'])
    if cue:
      raw = json.dumps(dict(published_at_unix=now, onroad=True, junction_inputs_valid=True, junction=cue))
      assert clear_junction_until(raw, now, now) == 0.
  assert kinds == [None, 'fork_candidate', 'fork_candidate', 'fork_candidate', 'fork', 'fork',
                   None, None, 'fork_candidate', 'fork']


def test_offline_match_does_not_survive_a_route_or_bad_fix(monkeypatch):
  sm, detector = Snapshot(), Junctions()
  sm.valid['navInstruction'] = False
  cs = NS(canValid=True, vEgo=20., standstill=False)
  d = iter([135., 115., 95., 70., 55., 39.])
  monkeypatch.setattr(detector, 'offline', lambda *args: next(d))
  for tick in range(6):
    now = 10.+tick
    sm.logMonoTime = dict.fromkeys(sm, int(now*1e9) - 1_000_000)
    if tick >= 3: cs.vEgo = 15.
    cue = detector.update(sm, cs, now)
    if tick == 3: assert cue is None
    if tick == 5: assert cue['kind'] == 'fork'
  sm.valid['navInstruction'] = True
  assert detector.update(sm, cs, 15.)['source'] == 'route'
  assert detector.matches == 0 and not detector.show_fork
