import json
from flask import Flask
import pytest

from openpilot.selfdrive.frogpilot.fleetmanager import drive_library as lib, helpers
from openpilot.selfdrive.frogpilot.tests.test_ragepilot_fleet import MemoryParams


def test_partial_recording(tmp_path, monkeypatch):
  monkeypatch.setattr(lib.dashcam, 'ROOT', tmp_path)
  monkeypatch.setattr(lib.diagnostics, 'ROOT', tmp_path)
  for i, stamp in enumerate([1., 1060.]):
    part = dict(run='abcdef123456', id=f'{i:012d}', frames=1200, start=stamp, keys=[[0,0],[30,3],[60,6]], size=8)
    (tmp_path / (part['id']+'.idx')).write_text(json.dumps(part))
    (tmp_path / (part['id']+'.hevc')).write_bytes(b'12345' if i else b'12345678')
  path = tmp_path/'20261015T155825Z-f971c65f-001.jsonl'
  with path.open('w') as stream:
    for i in range(3):
      row = dict(type='sample', t=1000+i if i else 1, mono=30+i, left_blinker=True,
                 lane=dict(lane_change='laneChangeStarting' if i else 'preLaneChange'))
      stream.write(json.dumps(row)+'\n')
    stream.write('{"t":')
  app = Flask(__name__)
  paired = parked = False
  lib.register(app, lambda: paired, lambda: parked)
  client = app.test_client()
  base = '/ragepilot/drives'
  trace = base+'/abcdef123456/trace'
  video = base+'/abcdef123456/000000000000.mp4'
  for url in (base,trace,video):
    assert client.get(url).status_code == 403
  paired = True
  for url in (base,trace,video):
    assert client.get(url).status_code == 409
  parked = True
  drive, = client.get(base).json['drives']
  assert drive['start'] == 1000 and drive['seconds'] == 61.5
  assert client.get(trace).json['events'] == [dict(at=1.,side='L')]
  assert client.get(trace).json['samples'][0][0] == 0
  assert client.get(base+'/other/000000000000.mp4').status_code == 404
  assert client.post(video).status_code == 405
  exports = []
  def export(parts, start, end, output, *, faststart):
    exports.append((parts[0]['id'], end, faststart))
    output.write_bytes(b'abcdef')

  monkeypatch.setattr(lib.dashcam, 'export', export)
  response = client.get(video, headers={'Range':'bytes=1-3'})
  assert response.status_code == 206 and response.data == b'bcd'
  assert response.headers['Content-Range'] == 'bytes 1-3/6'
  assert client.head(video).content_length == 6
  assert client.get(video, headers={'Range': 'bytes=4-'}).data == b'ef'
  assert client.get(video, headers={'Range': 'bytes=8-'}).status_code == 416
  assert exports == [('000000000000', 1200, True)]
  assert not list(tmp_path.glob('review-*'))
  paired = False
  assert client.get(video).status_code == 403
  paired, parked = True, False
  assert client.head(video).status_code == 409
  parked = True
  assert client.get(video.replace('abcdef123456', 'abcdef123450')).status_code == 404
  source = tmp_path/'000000000000.hevc'
  source.write_bytes(b'12345')
  changed = client.get(video, headers={'Range': 'bytes=0-1', 'If-Range': response.headers['ETag']})
  assert changed.status_code == 200 and changed.data == b'abcdef'
  assert exports[-1] == ('000000000000', 30, True)
  source.unlink()
  assert client.get(video).status_code == 404


def test_playback_overlapping_ranges_and_eviction(tmp_path, monkeypatch):
  monkeypatch.setattr(lib.dashcam, 'ROOT', tmp_path)
  exports = []

  def export(parts, start, end, output, *, faststart):
    name = parts[0]['id']
    exports.append(name)
    output.write_bytes(name.encode()*4096)

  monkeypatch.setattr(lib.dashcam, 'export', export)
  app = Flask(__name__)
  lib.register(app, lambda: True, lambda: True)
  c = app.test_client()
  urls = []
  for i in range(3):
    name = f'{i:012d}'
    data = dict(id=name, run='abcabc123456', start=60*i, frames=1200, size=3)
    (tmp_path/(name+'.hevc')).write_bytes(b'123')
    (tmp_path/(name+'.idx')).write_text(json.dumps(data))
    urls.append('/ragepilot/drives/abcabc123456/'+name+'.mp4')

  first = c.get(urls[0], headers={'Range':'bytes=2-32000'}, buffered=False)
  assert c.get(urls[0], headers={'Range':'bytes=-4'}).data == b'0000'
  assert c.head(urls[1]).status_code == c.head(urls[2]).status_code == 200
  assert first.data == b'0'*31999
  first.close()
  assert c.head(urls[0]).status_code == 200
  assert exports == [f'{i:012d}' for i in (0, 1, 2, 0)]
  assert not list(tmp_path.glob('review-*'))


def test_device_values(monkeypatch):
  saved = MemoryParams({'IsOffroad': True, 'CarModel': 'TOYOTA_CAMRY_TSS2', 'RagePilotSteeringMode': 'pulse',
                        'LaneChangeCustomizations':True, 'MinimumLaneChangeSpeed':'1.000000'})
  monkeypatch.setattr(helpers, 'params', saved)
  monkeypatch.setattr(helpers, 'params_memory', MemoryParams())
  monkeypatch.setattr(helpers, 'update_frogpilot_toggles', lambda: None)
  def read(change=None):
    return helpers.cockpit_controls(change, device=True)['values']
  assert read()['steering_mode'] == 'carrot'
  assert read()['confidence'] == 90 and read()['minimum_mph'] == 1
  for body in ({'steering_mode':'pulse'}, {'change_delay':1}, {'confidence':59}, {'confidence':True},
               {'confidence':91}, {'minimum_kph':25}, {'minimum_mph':-1}, {'width_ft':.23},
               {'lane_changes':1}, {'pickup':'bad'}, {'road_style':2}, {'takeoff_style':'bad'}):
    with pytest.raises(ValueError):
      read(body)
  with pytest.raises(ValueError):
    helpers.cockpit_controls({'steering_mode':'apex'})
  assert not saved.put_calls
  for key,value in [('steering_mode','apex'),('confidence',75),('road_style','2'),('personality','1'),
                    ('minimum_mph',12),('width_ft',4.5),('automatic_changes',True),('change_delay',.3),
                    ('pickup','gentle'),('takeoff_style','planner')]:
    assert read({key:value})[key] == value
  saved.values.update(IsMetric=True)
  assert 'minimum_mph' not in read()
  with pytest.raises(ValueError):
    read({'minimum_mph':30})
  saved.values.update(IsOnroad=True)
  with pytest.raises(ValueError):
    read({'confidence':85})


def test_scene_boundaries_and_access(tmp_path, monkeypatch):
  import gzip
  monkeypatch.setattr(lib.dashcam, 'ROOT', tmp_path)
  app = Flask(__name__)
  paired = parked = False
  lib.register(app, lambda: paired, lambda: parked)
  c = app.test_client()
  part = dict(id='000000000003', run='123abc456def', frames=20, start=0, size=3)
  path = tmp_path/(part['id']+'.idx')
  path.write_text(json.dumps(part))
  path.with_suffix('.hevc').write_bytes(b'abc')
  data = dict(road=dict(lines=[[], []], path=[[0,0,0]]*10))
  rows = [[part['run'], i, data] for i in [-1, *range(20), 20, 4]]
  path.with_suffix('.scene').write_text(json.dumps(['wrong', 0, data])+'\n'+'\n'.join(map(json.dumps, rows))+'\n[')
  query = '/ragepilot/drives/123abc456def/trace?scene='
  url = query+part['id']
  assert c.get(url).status_code == 403
  paired = True
  assert c.get(url).status_code == 409
  parked = True
  assert c.get(query+'000000000001').status_code == 404
  assert c.get('/ragepilot/drives').json['drives'][0]['parts'][0]['scene'] == 0
  reply = c.get(url, headers={'Accept-Encoding':'gzip'})
  assert reply.headers['Content-Encoding'] == 'gzip'
  frames = json.loads(gzip.decompress(reply.data))['frames']
  assert len(frames) == 20 and frames[-1] == [.95, data]
  video = '/ragepilot/drives/123abc456def/000000000003.mp4?sample='
  path.with_suffix('.split.mp4').write_bytes(b'test')
  assert c.get(video+'../other').status_code == 404
  assert c.get(video+'split', headers={'Range':'bytes=2-3'}).data == b'st'
  parked = False
  assert c.get(video+'split').status_code == 409
  parked = True
  path.with_suffix('.scene').unlink()
  path.with_suffix('.scene').symlink_to(path)
  assert c.get(url).json == dict(frames=[])
