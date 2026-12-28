import hashlib
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from openpilot.selfdrive.frogpilot.fleetmanager import cruise, dashcam as web, hal_tls
from openpilot.system.loggerd import dashcam as cam

ADDRESS = '192.168.1.20'
BASE = 'https://' + ADDRESS + ':8443'


@pytest.fixture
def root(tmp_path, monkeypatch):
  monkeypatch.setattr(web, 'ROOT', tmp_path)
  monkeypatch.setattr(web, 'CONFIG', tmp_path/'settings.json')
  monkeypatch.setattr(hal_tls, 'STORE', tmp_path)
  monkeypatch.setattr(web, 'networks', lambda active=False: [('home','Home')])
  monkeypatch.setattr(cam.shutil, 'disk_usage', lambda p: SimpleNamespace(free=20*1024**3))
  return tmp_path


def packet(n, key=False):
  return SimpleNamespace(idx=SimpleNamespace(encodeId=n,flags=8 if key else 0), header=b'h' if key else b'', data=b'v')


def test_segment_and_discontinuity(root):
  rec = cam.Recorder(root)
  rec.push(packet(0))
  for i in range(1,1221):
    rec.push(packet(i, (i-1)%30 == 0))
  first,second = cam.segments(root)
  assert first['closed'] and first['frames']==1200 and not second['closed']
  assert first['keys'][1] == [30,31]
  rec.push(packet(1223))
  rec.push(packet(1224,True))
  rec.close()
  parts = cam.segments(root)
  assert parts[-1]['run'] != parts[-2]['run']
  assert (root/(parts[-1]['id']+'.hevc')).read_bytes()==b'hv'


@pytest.mark.parametrize('minutes',cam.MODES)
def test_overwrite(root,minutes):
  cam.save(web.CONFIG,dict(minutes=minutes))
  entries=[dict(id=str(i),frames=1200) for i in range(minutes)]
  clip = root/'clip-1.mp4'
  clip.touch()
  for ext in ('idx','sent','hevc'):
    (root/('0.'+ext)).touch()
  assert cam.prune(root,entries,1200)
  assert len(entries)==minutes-1 and entries[0]['id']=='1'
  assert clip.exists() and not list(root.glob('0.*'))


def test_pairing_and_keys(root):
  client=hal_tls.voice_app(ADDRESS).test_client()

  def post(action,origin=BASE,**data):
    return client.post('/dashcam',json=dict(action=action,**data),base_url=BASE,headers={'Origin':origin})

  assert post('state').status_code==403
  (root/'max-phone.sha256').write_bytes(hashlib.sha256(b'test').digest())
  client.set_cookie(cruise.COOKIE,'test',domain=ADDRESS)
  assert post('list',origin='https://other').status_code==403
  assert b'Client secret' in client.get('/integrations',base_url=BASE).data
  assert b'Cut a clip' in client.get('/dashcam',base_url=BASE).data
  assert post('settings',minutes=15,wifi='',target='drive').status_code==400
  assert post('keys',values={'url':'http://example.org'}).status_code==400
  assert post('keys',values={'url':'https://example.org/in','bearer':'hidden'*140}).status_code==200
  state=post('state')
  assert b'hidden' not in state.data and 'bearer' in state.json['configured']
  assert post('settings',minutes=30,wifi='home',target='custom').status_code==200
  assert post('settings',minutes=30,wifi='away',target='custom').status_code==400
  assert web.CONFIG.stat().st_mode & 0o077 == 0


def test_auto_wifi_and_manual_override(root):
  cfg=dict(url='https://example.org/video',wifi='other',target='custom',since=1)
  cam.save(web.CONFIG,cfg)
  cam.save(root/'0001.idx',dict(id='0001',closed=True,start=2,frames=600))
  with patch.object(web,'upload') as upload, patch.object(web,'export') as export:
    with pytest.raises(ValueError):
      web.step()
    export.assert_not_called()
    path=root/'clip-a.mp4'
    path.touch()
    cam.save(path.with_suffix('.job'),dict(target='custom'))
    web.step()
    upload.assert_called_once_with(path,path.name,cfg,'custom',False)
    cfg['wifi']='home'
    cam.save(web.CONFIG,cfg)
    web.step()
    web.step()
    assert upload.call_count==2 and (root/'0001.sent').exists()


def test_drive_stream(root):
  cfg=dict(client_id='client',client_secret='secret',refresh_token='token',folder='folder')
  cam.save(web.CONFIG,cfg)
  path=root/'clip-1.mp4'
  path.write_bytes(b'x'*200000)
  path.with_suffix('.job').touch()
  with patch.object(web.requests,'Session') as session:
    client=session.return_value.__enter__.return_value
    client.post.return_value.json.return_value={'access_token':'short'}
    client.post.return_value.headers={'Location':'https://www.googleapis.com/upload/test'}
    def put(url, data, **kwargs):
      assert data.read()==b'x'*131072
      assert data.read()==b'x'*68928
      return SimpleNamespace(status_code=200)
    client.put.side_effect=put
    web.upload(path,path.name,cfg,'drive',False)
    assert client.post.call_args.kwargs['json']['parents']==['folder']


def test_custom_stream(root):
  cfg=dict(url='https://example.org/video?key=one',bearer='test',wifi='home')
  cam.save(web.CONFIG,cfg)
  path=root/'auto.mp4'
  path.write_bytes(b'video')
  with patch.object(web.socket,'getaddrinfo',return_value=[(0,0,0,0,('8.8.8.8',443))]), patch.object(web.urllib3,'HTTPSConnectionPool') as pool:
    def receive(method,url,**kwargs):
      assert method=='PUT' and url=='/video?key=one'
      assert kwargs['body'].read()==b'video'
      assert kwargs['headers']['Authorization']=='Bearer test'
      assert not kwargs['redirect']
      return SimpleNamespace(status=204,close=lambda:None)
    pool.return_value.__enter__.return_value.urlopen.side_effect=receive
    web.upload(path,'road.mp4',cfg,'custom',True)


def test_model_frames_are_local_gated_and_pruned_with_video(root):
  import json
  health = dict(onroad=True, recording=True, recording_enabled=True, published_at_unix=cam.time.time(),
                cockpit=dict(road=dict(frame=102, path=[], lines=[[], []])))
  rec = cam.Recorder(root, lambda: json.dumps(health))
  for i in range(24):
    if i == 8:
      health['recording_enabled'] = False
      health['cockpit']['road']['frame'] = 110
    if i == 12:
      health.update(recording_enabled=True, published_at_unix=0)
    if i == 16:
      health.update(published_at_unix=cam.time.time(), cockpit=None)
    if i == 20:
      health['cockpit'] = dict(road=dict(frame=40))
    pkt = packet(i, i == 0)
    pkt.idx.frameId = 100+i
    rec.push(pkt)
  rec.close()
  part, = cam.segments(root)
  assert part['frames'] == 24
  path = root/(part['id']+'.scene')
  assert path.stat().st_mode & 0o077 == 0
  (run, frame, data), = [json.loads(line) for line in path.read_text().splitlines()]
  assert (run, frame, data['road']['frame']) == (part['run'], 2, 102)
  assert cam.prune(root, [part], 60*60*20)
  assert not path.exists()
