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
