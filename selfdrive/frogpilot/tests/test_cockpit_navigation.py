import json
import time
from types import SimpleNamespace as NS
from unittest.mock import patch

from flask import Flask
import pytest

from cereal import messaging
from openpilot.selfdrive.frogpilot.diagnostics import HEALTH_KEY
from openpilot.selfdrive.frogpilot.fleetmanager import helpers, navigation
from openpilot.selfdrive.frogpilot.fleetmanager.fleet_manager import app as manager
from openpilot.selfdrive.frogpilot.navigation import display_route
from openpilot.selfdrive.frogpilot.navigation.junctions import SCALE
from openpilot.selfdrive.frogpilot.navigation.streets import Streets, SignalMotion, features
from openpilot.selfdrive.frogpilot.tests.test_ragepilot_fleet import MemoryParams


def point(n, e=0):
  return n/SCALE, e/SCALE


def test_connected_streets_and_directional_speeds():
  street = [point(0), point(30), point(80)]
  ways = [(street, False, 2, 18., 12.), ([point(80), point(150)], False, 4, 21., 13.),
          ([point(30, -75), point(30), point(30, 70)], False, 2, None, None),
          ([point(65, -90), point(65, 90)], False, 2, None, None)]
  graph = Streets(point(0), ways)
  assert graph.ahead(point(10), 0) == dict(lanes=2, limit=18., crossings=[[20., [[-90, 2], [90, 2]]]], next=[70., 21.])
  assert graph.ahead(point(20), 180) == dict(lanes=2, limit=12.)
  assert graph.ahead(point(10, 15), 0) == {}
  assert not Streets(point(0), [(street, True, 2, 10, 12)]).ahead(point(10), 180)
  parallel = ([point(0, 3), point(90, 3)], False, 2, 8., 8.)
  assert not Streets(point(0), ways+[parallel]).ahead(point(10, 1), 0)


def test_validated_signs():
  packet = messaging.new_message('frogpilotCarState').frogpilotCarState
  packet.dashboardSpeedLimit = 15.
  packet.roadSignType, packet.roadSignMonoTime = 113, 10_000_000_000
  assert features(packet, 10., {'limit':20}, {'limit':18}) == dict(limit=15., source='car', rsa='stop')
  packet.dashboardSpeedLimit = float('nan')
  assert features(packet, 12., {'limit':20}, {'limit':18}) == dict(limit=18., source='route')
  assert features(packet, 9., {'limit':20}, {}) == dict(limit=20., source='map')
  packet.roadSignType = 114
  assert features(packet, 10., {}, {}) == dict(rsa='yield')
  packet.roadSignType = 0
  assert not features(packet, 10., {}, {})
  assert not display_route.cues(None, 'unknown', 1., 'unknown', 2.)
  assert not display_route.cues(None, 'stopSign', -1, 'right', 111)


def leg():
  a, b, c, d = [point(n,e)[::-1] for n,e in [(0,0),(40,0),(100,0),(100,50)]]
  return dict(annotation=dict(maxspeed=[dict(speed=36., unit='km/h')]*3), steps=[
    dict(duration=10, geometry=dict(coordinates=[a,b,c]), intersections=[dict(geometry_index=1, stop_sign=True)]),
    dict(duration=5, geometry=dict(coordinates=[c,d]), maneuver=dict(modifier='right', instruction='Turn right'),
         intersections=[dict(geometry_index=2, traffic_signal=True)]),
    dict(duration=0, geometry=dict(coordinates=[d,d]), maneuver=dict(type='arrive', instruction='Arrive'))])


def test_directed_route_and_gaps():
  route = display_route.Route(leg())
  def match(n, e=0, bearing=0):
    return route.locate(point(n,e), bearing, True)
  signs, nav = match(10)
  assert signs == dict(limit=10., control=[30.,'stop'], turn=[90.,'right'])
  assert nav['instruction']=='Turn right' and nav['remaining']==140 and nav['distance']==90
  assert match(51)[0]['control']==[49.,'signal']
  assert not match(60, 0, 180)
  assert not match(60, 40)
  assert 'control' not in match(100, 8, 90)[0]
  assert match(100, 44, 90)[1]['arrived']


def test_cancel_replacement_and_gps_loss(monkeypatch):
  class Work:
    def done(self):
      return True
    def result(self):
      return display_route.Route(leg())
  params = MemoryParams()
  guide = display_route.Guide(params)
  monkeypatch.setattr(guide.worker, 'submit', lambda *_: Work())
  monkeypatch.setenv('MAPBOX_TOKEN', 'dummy')
  fix = point(10), 0
  params.put('NavDestination', json.dumps(dict(latitude=1, longitude=2)))
  assert guide.update(None, 0, 1)[1]['status']=='Waiting for GPS'
  assert not guide.update(fix, 10, 2)[0]
  params.put('NavDestination', json.dumps(dict(latitude=3, longitude=4)))
  assert not guide.update(fix, 10, 3)[0]
  assert guide.update(fix, 10, 4)[0]['control'][1]=='stop'
  assert not guide.update(None, 0, 5)[0]
  assert not guide.update((point(60,60),0), 0, 6)[0]
  assert not guide.update((point(60,60),0), 0, 10)[0]
  assert guide.pending
  params.remove('NavDestination')
  assert guide.update(fix, 10, 11)==({}, {})
  assert guide.route is None


def test_motion_is_not_a_signal_phase():
  class Snapshot(dict):
    pass
  sm = Snapshot({s:getattr(messaging.new_message(s),s) for s in ('modelV2', 'radarState')})
  sm['liveTracks'] = []
  sm.alive = dict.fromkeys(sm, True)
  sm.valid = dict.fromkeys(sm, True)
  cs = NS(gearShifter='drive', vEgo=0., aEgo=0., standstill=True, brakePressed=True)
  state = SignalMotion()
  def tick(t, x=14, kind='signal'):
    sm.logMonoTime = dict.fromkeys(sm, round(t*1e9)-1_000_000)
    return state.update(sm, cs, dict(control=[x, kind]), t)
  assert not tick(10)
  assert not tick(10.4)
  assert not tick(10.8)
  assert tick(11.2)=='stopped'
  cs.standstill,cs.brakePressed,cs.vEgo = False,False,1.3
  assert tick(11.4)=='moving'
  sm['radarState'].leadOne.status = True
  sm['radarState'].leadOne.dRel = 8
  assert not tick(11.6)
  sm['radarState'].leadOne.status = False
  assert not tick(11.8)
  cs.vEgo,cs.aEgo = 5.,-1.
  assert not tick(12)
  assert not tick(12.2, 13)
  assert tick(12.5, 11.5)=='slowing'
  assert not tick(12.7, 10, 'stop')
  sm['liveTracks'] = [NS(dRel=6., yRel=.2)]
  assert not tick(13)
  assert not tick(13.5)
  sm.valid['liveTracks']=False
  sm['liveTracks']=[]
  assert not tick(13.9)


def test_paired_navigation_and_key_privacy(monkeypatch):
  monkeypatch.delenv('MAPBOX_TOKEN',raising=False)
  app = Flask(__name__)
  p, mem = MemoryParams(), MemoryParams()
  # MemoryParams.get returns bytes regardless of requested encoding.
  read = p.get
  p.get = lambda key, encoding=None: (read(key) or b'').decode(encoding) if encoding else read(key)
  paired = offroad = False
  navigation.register(app, lambda:paired, lambda:offroad)
  url='https://example.local:8443'
  client=app.test_client()
  def api(body=None, origin=url):
    args = dict(base_url=url, headers={'Origin':origin})
    return client.get('/ragepilot/navigation', **args) if body is None else client.post('/ragepilot/navigation',json=body,**args)
  with patch.object(helpers,'params',p), patch.object(helpers,'params_memory',mem):
    assert api().status_code==403
    assert api({'action':'stop'}).status_code==403
    paired=True
    assert api({'action':'stop'},'https://different.invalid').status_code==403
    assert api({'public':'pk.12345678'}).status_code==409
    offroad=True
    assert api({'public':'sk.12345678'}).status_code==400
    response=api({'public':'pk.12345678'})
    assert response.json['keys']['public_configured'] and b'12345678' not in response.data
    assert api({'search':'0,200'}).status_code==400
    dest=api({'search':'1,2'}).json['results'][0]
    assert not p.get('NavDestination')
    assert api({'destination':dest}).json['active']==dest
    raw=p.get('NavDestination')
    mem.put(HEALTH_KEY, json.dumps(dict(onroad=True,published_at_unix=time.time(),_destination=display_route.route_id(raw),
                                       _guidance=dict(instruction='PRIVATE'))))
    assert api().json['guidance']['instruction']=='PRIVATE'
    assert b'PRIVATE' not in manager.test_client().get('/ragepilot/health').data
    assert not api({'action':'stop'}).json['active']
    assert not p.get('NavDestination')
    assert len(api().json['saved'])==1
    assert api({'secret':'sk.12345678'}).status_code==400
