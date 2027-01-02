import hashlib
import struct
from types import SimpleNamespace as NS
from unittest.mock import patch

from cereal import log
from openpilot.selfdrive.frogpilot.diagnostics import cockpit_snapshot, road_geometry
from openpilot.selfdrive.frogpilot.fleetmanager import cruise, hal_tls, road_view
from openpilot.selfdrive.frogpilot.tests.test_ragepilot_fleet import MemoryParams


def test_geometry_and_pose():
  def line(y):
    return NS(x=list(range(33)), y=[y]*33, z=[1.3]*33)
  model = NS(laneLines=[line(-5), line(-1.7), line(1.9)], position=line(0), frameId=42)
  calibration = NS(calStatus='calibrated',rpyCalib=[.01,.02,.03],height=[1.3])
  data = cockpit_snapshot(dict(radar_leads=[dict(slot=0,lateral=.5,gap=20)]), model, calibration)
  road = data['road']
  assert road['frame']==42 and road['pose']==[.01,.02,.03,1.3]
  assert len(road['path'])==17 and road['lines'][0][0]==[0,-1.7,1.3]
  assert data['lead_right']==-.5 and data['gap']==20
  model.laneLines[1].y[2]=float('nan')
  calibration.calStatus='uncalibrated'
  road=road_geometry(model,calibration)
  assert road['lines'][0]==[] and road['pose'] is None


def test_stream_starts_and_recovers_at_keyframes():
  def packet(i,key=False):
    event=log.Event.new_message()
    p=event.init('qRoadEncodeData')
    p.idx.encodeId=i
    p.idx.frameId=i+12
    p.idx.flags=8 if key else 0
    p.header=b'h' if key else b''
    p.data=b'v'
    return event.to_bytes()
  source=iter([packet(1),packet(2,True),packet(3),packet(5),packet(6,True),None])
  sock=NS(receive=lambda: next(source))
  assert list(road_view.packets(sock,lambda:True))==[
    struct.pack('!IIB',2,14,1)+b'hv',struct.pack('!IIB',1,15,0)+b'v',struct.pack('!IIB',2,18,1)+b'hv']
  assert list(road_view.packets(sock,lambda:False))==[]


def test_phone_permissions_and_standby(tmp_path):
  addr='192.168.1.20'
  base='https://'+addr+':8443'
  with patch.object(hal_tls,'STORE',tmp_path):
    client=hal_tls.voice_app(addr).test_client()
  def post(route,body,origin=base):
    return client.post('/road/'+route,base_url=base,headers={'Origin':origin},json=body)
  assert post('live',{}).status_code==403
  assert post('standby',{}).status_code==403
  (tmp_path/'max-phone.sha256').write_bytes(hashlib.sha256(b'phone').digest())
  client.set_cookie(cruise.COOKIE,'phone',domain=addr)
  assert post('live',{},'https://other').status_code==403
  state=MemoryParams(dict(IsOffroad=True,QOLVisuals=True))
  shared=MemoryParams()
  with patch('openpilot.common.params.Params',side_effect=lambda *args:shared if args else state):
    assert post('standby',dict(enabled=1)).status_code==400
    assert post('standby',dict(enabled=True)).json['enabled']
    assert shared.get_bool('FrogPilotTogglesUpdated')
    shared.values['IsOnroad']=True
    assert post('standby',dict(enabled=False)).status_code==409
    assert state.put_calls==[('StandbyMode',True)]


def test_recorded_replay_is_paired_and_supports_seeking(tmp_path):
  addr='192.168.1.20'
  base='https://'+addr+':8443'
  with patch.object(hal_tls,'STORE',tmp_path):
    client=hal_tls.voice_app(addr).test_client()
  with patch.object(road_view,'REPLAYS',tmp_path):
    drive=tmp_path/'1'
    drive.mkdir()
    (drive/'drive.mp4').write_bytes(b'0123456789')
    assert client.get('/replay/1/drive.mp4',base_url=base).status_code==403
    assert b'Pair your phone' in client.get('/replay',base_url=base).data
    (tmp_path/'max-phone.sha256').write_bytes(hashlib.sha256(b'phone').digest())
    client.set_cookie(cruise.COOKIE,'phone',domain=addr)
    assert b'3D drive' in client.get('/replay',base_url=base).data
    response=client.get('/replay/1/drive.mp4',base_url=base,headers={'Range':'bytes=2-5'})
    assert response.status_code==206 and response.data==b'2345'
    assert client.get('/replay/1/other',base_url=base).status_code==404


def test_preview_startup_timeout_and_cleanup():
  event = log.Event.new_message()
  packet = event.init('qRoadEncodeData')
  packet.idx.flags = 8
  packet.header = b'h'
  packet.data = b'v'
  raw = event.to_bytes()
  source = iter([None, raw, None])
  sock = NS(receive=lambda: next(source))
  frames = list(road_view.packets(sock, lambda: True, startup_timeout=4))
  assert len(frames) == 1 and frames[0].endswith(b'hv')

  from unittest.mock import MagicMock
  from flask import Flask
  from openpilot.system.manager.headless import configure
  app = Flask(__name__)
  configure(app, lambda: True)
  client = app.test_client()
  headers = {'Origin': 'http://localhost'}
  camera, encoder = MagicMock(), MagicMock()
  camera.poll.return_value = encoder.poll.return_value = None
  with patch.object(road_view, 'preview_ready', return_value=True), \
       patch.object(road_view.subprocess, 'run', return_value=NS(returncode=1)), \
       patch.object(road_view.subprocess, 'Popen', side_effect=[camera, encoder]) as launch, \
       patch('msgq.sub_sock', return_value=NS(receive=lambda: raw)):
    assert client.post('/road/live').status_code == 403
    assert client.post('/road/live', headers={'Origin': 'https://other'}).status_code == 403
    launch.assert_not_called()
    with client.post('/road/live', headers=headers, buffered=False) as stream:
      assert stream.status_code == 200
      assert next(iter(stream.response)).endswith(b'hv')
      assert client.post('/road/live', headers=headers).status_code == 409
      assert launch.call_count == 2
      assert all(call.kwargs['env']['DISABLE_DRIVER'] == '1' for call in launch.call_args_list)
    for child in (camera, encoder):
      child.terminate.assert_called_once()
      child.wait.assert_called_once()
    assert not road_view.stream_lock.locked()


def test_preview_thermal_and_road_gate():
  health = dict(published_at_unix=road_view.time.time(), max_cpu_temp_c=40., onroad=False)
  with patch('openpilot.selfdrive.frogpilot.ragepilot.read_json_status', return_value=health):
    assert road_view.preview_ready(lambda: True)
    assert not road_view.preview_ready(lambda: False)
    for change in (dict(onroad=True), dict(max_cpu_temp_c=80.), dict(max_cpu_temp_c=None), dict(published_at_unix=0)):
      with patch('openpilot.selfdrive.frogpilot.ragepilot.read_json_status', return_value={**health, **change}):
        assert not road_view.preview_ready(lambda: True)


def test_screenless_onroad_only_subscribes_to_existing_encoder():
  from flask import Flask
  from openpilot.system.manager.headless import configure, camera_ready
  app = Flask(__name__)
  state = dict(manager=True, ignition=True, started=True, encoding=True, checked=35)
  assert camera_ready(state, 35.5)
  for name in ('manager', 'ignition', 'started', 'encoding'):
    assert not camera_ready(dict(state, **{name: False}), 35.5)
  assert not camera_ready(state, 36)
  assert not camera_ready(state, 34)
  configure(app, lambda: False, lambda: dict(camera=camera_ready(state, 35.5)))
  client = app.test_client()
  headers = {'Origin': 'http://localhost'}
  event = log.Event.new_message()
  packet = event.init('qRoadEncodeData')
  packet.idx.flags = 8
  packet.data = b'v'
  raw = event.to_bytes()
  with patch.object(road_view.subprocess, 'Popen') as launch, \
       patch('msgq.sub_sock', return_value=NS(receive=lambda: raw)) as subscribe:
    assert client.post('/road/drive').status_code == 403
    assert client.post('/road/drive', headers={'Origin': 'http://other'}).status_code == 403
    assert client.post('/road/live', headers=headers).status_code == 409
    assert client.post('/ragepilot/controls', headers=headers).status_code == 409
    assert client.post('/ragepilot/models', headers=headers).status_code == 409
    subscribe.assert_not_called()
    with client.post('/road/drive', headers=headers, buffered=False) as stream:
      assert stream.status_code == 200
      assert next(iter(stream.response)).endswith(b'v')
      assert client.post('/road/drive', headers=headers).status_code == 409
      state['ignition'] = False
      with patch.object(road_view.time, 'monotonic', return_value=1e12):
        assert list(stream.response) == []
    assert client.post('/road/drive', headers=headers).status_code == 409
    subscribe.assert_called_once_with('qRoadEncodeData', timeout=300)
    launch.assert_not_called()
    assert not road_view.stream_lock.locked()


def test_live_display_is_independent_of_recording_and_drops_stale_sources():
  from openpilot.selfdrive.frogpilot.diagnostics import live_cockpit

  def line(y):
    return NS(x=list(range(33)), y=[y]*33, z=[1.3]*33)
  model = NS(laneLines=[line(y) for y in (-5, -1.6, 1.8, 5)], laneLineProbs=[.2,.8,.8,.3],
             roadEdges=[line(-6),line(6)], roadEdgeStds=[.1,float('nan')], meta=NS(laneChangeState='off'),
             position=line(0), frameId=52)
  cs = NS(canValid=True, vEgo=12, steeringAngleDeg=2, aEgo=-.5, leftBlinker=True, rightBlinker=False,
          leftBlindspot=False, rightBlindspot=True)

  class Messages(dict):
    pass

  sm = Messages(modelV2=model, liveCalibration=NS(calStatus='calibrated', rpyCalib=[0,0,0], height=[1.3]),
                frogpilotCarState=NS(dashboardSpeedLimit=22.35), carControl=NS(latActive=False,longActive=False),
                controlsState=NS(vCruise=90, experimentalMode=False), liveLocationKalman=NS(gpsOK=True))
  sm.alive = sm.valid = dict.fromkeys(sm, True)
  sm.logMonoTime = dict.fromkeys(sm, 10_000_000_000)
  d = live_cockpit(sm, 10.1, cs)
  assert d['speed'] == 12 and d['limit'] == 22.35 and d['cruise'] == 25
  assert d['blinkers'] == [True,False] and d['blindspots'] == [False,True]
  assert d['road']['edges'][0]['strength'] == .9 and d['road']['edges'][1] is None
  assert d['road']['outer'][1]['strength'] == .3 and d['road']['frame'] == 52
  sm.logMonoTime['liveCalibration'] = 8_000_000_000
  assert live_cockpit(sm, 10.1, cs)['road']['pose'] is None
  sm.logMonoTime['modelV2'] = 9_000_000_000
  d = live_cockpit(sm, 10.1, cs)
  assert d['speed'] == 12 and d['road'] is None and d['left'] is None
  assert live_cockpit(sm, 10.3, cs) is None
  sm.logMonoTime['modelV2'] = 10_300_000_000
  d = live_cockpit(sm, 10.3, cs)
  assert d['speed'] is None and d['road']['frame'] == 52 and 'limit' not in d


def test_wifi_https_display(monkeypatch):
  from flask import Flask, jsonify
  from ipaddress import IPv4Network
  from werkzeug.test import Client
  from openpilot.system.manager.headless import configure
  from openpilot.system.manager.screenless_wifi import wifi_display
  monkeypatch.setenv('AGNOS_VERSION', '20.8')
  app = Flask(__name__)
  app.add_url_rule('/', 'home', lambda: 'Drive')
  app.add_url_rule('/ragepilot/health', 'health', lambda: jsonify(fresh=True, session='private', model='sample'))
  configure(app, lambda: True, lambda: dict(camera=False, observer=True))
  address = '192.168.4.22'
  client = Client(wifi_display(app, address, IPv4Network('192.168.4.0/22'), 'comma-test.local'))
  base = 'https://' + address + ':8443'
  args = dict(base_url=base, environ_overrides={'REMOTE_ADDR': '192.168.5.35'})
  assert client.get('/', **args).status_code == 200
  assert client.get('/', base_url='https://comma-test.local:8443', environ_overrides=args['environ_overrides']).status_code == 200
  data = client.get('/ragepilot/health', **args).json
  assert data['model'] == 'sample' and data['observer'] and not data['writable'] and 'session' not in data
  for url in ['/ragepilot/trips', '/tools', '/error_logs', '/footage', '/ragepilot/models']:
    assert client.get(url, **args).status_code == 403
  for url in ['/ragepilot/controls', '/ragepilot/models', '/tools']:
    assert client.post(url, headers={'Origin':base}, **args).status_code == 403
  for url in ['/road/live', '/road/drive']:
    assert client.post(url, headers={'Origin':'https://other'}, **args).status_code == 403
  assert client.post('/road/drive', headers={'Origin':base}, **args).status_code == 409
  assert client.get('/', headers={'Host':'localhost:8082'}, **args).status_code == 403
  assert client.get('/', base_url=base, environ_overrides={'REMOTE_ADDR':'10.8.1.1'}).status_code == 403


def test_approved_phone_cruise_off_settings(tmp_path, monkeypatch):
  import json
  import time
  from flask import Flask
  from unittest.mock import Mock
  from openpilot.system.manager import screenless_controls as sc
  from openpilot.system.manager.headless import configure
  monkeypatch.setenv('AGNOS_VERSION', '20.8')
  fleet = Mock()
  fleet.get_ragepilot_models.side_effect = lambda: dict(models=[dict(id='one', installed=True), dict(id='two', installed=True)],
                                                       randomizer=False, selected='one', environment='private')
  fleet.cockpit_controls.side_effect = lambda *a, device=False, live=False: dict(values=dict(speed_limit_controller=False,telemetry=True))
  offroad, quiet = False, True
  phone = sc.PhoneSettings(fleet, lambda:offroad, lambda:quiet, tmp_path)
  address = '192.168.4.3'
  monkeypatch.setattr(sc, 'neighbor', lambda ip: 'aa')
  grant = dict(address=address, mac='aa', until=time.monotonic()+60, boot=sc.BOOT.read_text().strip())
  phone.grant.write_text(json.dumps(grant))
  app = Flask(__name__)
  configure(app, lambda:offroad, lambda:dict(observer=True), phone)
  client = app.test_client()
  base = 'https://example.local:8443'
  def post(path, data, origin=base, ip=address, browser=client):
    return browser.post(path,base_url=base,json=data,headers={'Origin':origin},
                        environ_overrides={'ragepilot.wifi': True,'REMOTE_ADDR':ip})
  auth = '/ragepilot/phone'
  assert post(sc.MODELS, {'model':'two'}).status_code == 403
  assert post(auth, {}, 'https://other').status_code == 403
  assert not post(auth, {}, ip='192.168.4.4').json['paired']
  claim = post(auth, {})
  assert claim.json['paired'] and 'HttpOnly' in claim.headers['Set-Cookie'] and not phone.grant.exists()
  assert not post(auth, {}, browser=app.test_client()).json['paired']
  other = app.test_client()
  def reopen(path):
    return other.get(path, base_url=base, environ_overrides={'ragepilot.wifi':True,'REMOTE_ADDR':'192.168.4.99'})
  assert reopen(sc.MODELS).json['recognized'] and not reopen(sc.MODELS).json['model_reboot']
  assert not reopen(sc.CONTROLS).json['staging']
  assert post(sc.CONTROLS, {'speed_limit_controller':True}, browser=other).status_code == 403
  assert post('/ragepilot/cruise', {'action':'choices'}, browser=other).status_code == 403
  monkeypatch.setattr(sc, 'neighbor', lambda ip: 'bb')
  assert reopen(sc.MODELS).status_code == 403
  monkeypatch.setattr(sc, 'neighbor', lambda ip: 'aa')
  quiet = False
  assert post(sc.CONTROLS, {'telemetry':False}).status_code == 200
  fleet.cockpit_controls.assert_any_call({'telemetry':False}, device=True, live=True)
  assert post(sc.CONTROLS, {'speed_limit_controller':1}).status_code == 400
  fleet.cockpit_controls.reset_mock()
  assert post(sc.MODELS, {'model':'two'}, 'https://other').status_code == 403
  assert post('/ragepilot/cruise', {}).status_code == 403
  assert post('/ragepilot/model-reboot', {}).status_code == 400
  assert post('/ragepilot/model-reboot', {'cancelDevice':True}).status_code == 400
  assert post(sc.MODELS, {'model':'two'}).status_code == 403
  models = client.get(sc.MODELS, base_url=base, environ_overrides={'ragepilot.wifi':True}).json
  assert models['model_reboot'] and 'environment' not in models
  assert post(sc.CONTROLS, {'speed_limit_controller':True}).json['queued']['speed_limit_controller']
  phone.tick()
  fleet.set_ragepilot_model.assert_not_called()
  assert all(not call.args for call in fleet.cockpit_controls.call_args_list)
  # Choosing the current value again cancels the waiting change.
  assert not post(sc.CONTROLS, {'speed_limit_controller':False}).json['queued']
  assert post(sc.CONTROLS, {'speed_limit_controller':True}).json['queued']
  quiet = True
  phone.tick()
  phone.tick()
  fleet.cockpit_controls.assert_called_with({'speed_limit_controller':True}, device=True, live=True)
  assert not phone.pending
  offroad, quiet = True, False
  assert post(sc.CONTROLS, {'telemetry':False}).status_code == 200
  fleet.cockpit_controls.assert_called_with({'telemetry':False}, device=True)


def test_screenless_wifi_cockpit_without_browser_pairing(tmp_path, monkeypatch):
  from flask import Flask
  from ipaddress import IPv4Network
  from unittest.mock import Mock
  from werkzeug.test import Client
  from openpilot.selfdrive.frogpilot.fleetmanager import drive_library
  from openpilot.system.manager import screenless_controls as sc
  from openpilot.system.manager.headless import configure
  from openpilot.system.manager.screenless_wifi import wifi_display

  monkeypatch.setenv('AGNOS_VERSION', '20.8')
  monkeypatch.delenv('RAGEPILOT_REQUIRE_PAIRING', raising=False)
  monkeypatch.setattr(drive_library, 'recordings', lambda: {})
  monkeypatch.setattr(sc, 'neighbor', lambda ip: None)
  fleet = Mock()
  fleet.cockpit_controls.side_effect = lambda **kw: dict(values={})
  offroad = True
  phone = sc.PhoneSettings(fleet, lambda: offroad, lambda: False, tmp_path)
  app = Flask(__name__)
  configure(app, lambda: offroad, lambda: dict(observer=False), phone)
  path = '/ragepilot/drives'
  for ip, subnet, remote in [('192.168.4.22', '192.168.4.0/22', '192.168.4.39'), ('172.20.10.2', '172.20.10.0/28', '172.20.10.1')]:
    base = 'https://' + ip + ':8443'
    args = dict(base_url=base, environ_overrides={'REMOTE_ADDR': remote})
    client = Client(wifi_display(app, ip, IPv4Network(subnet), 'comma-test.local'), use_cookies=False)
    response = client.get(path, **args)
    assert response.status_code == 200 and response.json['drives'] == []
    auth = client.post('/ragepilot/phone', json={}, headers={'Origin':base}, **args)
    assert auth.json['network_access'] and 'Set-Cookie' not in auth.headers
    assert client.get(sc.CONTROLS, **args).json['writable']
    assert client.get(path, headers={'Host': 'other.test'}, **args).status_code == 403
    assert client.get(path, base_url=base, environ_overrides={'REMOTE_ADDR':'10.0.0.1'},
                      headers={'X-Forwarded-For':remote}).status_code == 403
    assert client.get(path, base_url=base.replace('https:', 'http:'), environ_overrides=args['environ_overrides']).status_code == 403
    assert client.post(sc.CONTROLS, json={'telemetry':False}, headers={'Origin':'https://other.test'}, **args).status_code == 403
    assert client.get('/ragepilot/drives/unknown/trace', **args).status_code == 404
    assert client.get('/ragepilot/drives/unknown/unknown.mp4', **args).status_code == 404
    offroad = False
    assert client.get(path, **args).status_code == 409
    assert not client.get(sc.CONTROLS, **args).json['writable']
    assert client.post('/ragepilot/cruise', json={'action':'choices'}, headers={'Origin':base}, **args).status_code == 409
    offroad = True
    assert not phone.key.exists()
  monkeypatch.setenv('RAGEPILOT_REQUIRE_PAIRING','1')
  strict = Client(wifi_display(app, ip, IPv4Network(subnet)), use_cookies=False)
  assert strict.get(path, **args).status_code == 403
