"""Paired cockpit footage, stream-copy export and single-file upload worker."""
from contextlib import ExitStack
from pathlib import Path
import ipaddress
import os
import re
import secrets
import shutil
import socket
import subprocess
import threading
import time
from urllib.parse import urlsplit

from flask import abort, jsonify, render_template, request, send_file
import requests
import urllib3

from openpilot.system.loggerd.dashcam import FPS, MODES, RESERVE, ROOT, read, save, segments

CONFIG = ROOT/'settings.json'
MAP_KEYS = ('MapboxPublicKey', 'MapboxSecretKey', 'GMapKey', 'AMapKey1', 'AMapKey2', 'AssistNowToken')
PRIVATE = ('client_id', 'client_secret', 'refresh_token', 'folder', 'url', 'bearer')
export_lock = threading.Lock()
settings_lock = threading.Lock()
wake = threading.Event()


def networks(active=False):
  cmd = ['nmcli', '-t', '-f', 'UUID,TYPE,DEVICE,NAME', 'connection', 'show']
  rows = subprocess.check_output(cmd + (['--active'] if active else []), timeout=4, text=True)
  for row in rows.splitlines():
    uid, kind, device, name = row.split(':', 3)
    if kind == '802-11-wireless' and (not active or device == 'wlan0'):
      yield uid, name.replace(r'\:', ':')


def ready(cfg, target):
  if target == 'drive':
    return all(cfg.get(k) for k in PRIVATE[:3])
  return target == 'custom' and bool(cfg.get('url'))


def endpoint(url):
  u = urlsplit(url)
  if u.scheme != 'https' or not u.hostname or u.username is not None or u.fragment or u.port not in (None, 443):
    raise ValueError('Use a public HTTPS upload URL on port 443.')
  return u


def export(parts, start, end, output, *, faststart=False):
  """Read only published bytes, including from an open segment."""
  if not 0 <= start < end <= sum(p['frames'] for p in parts) or end-start > 300*FPS:
    raise ValueError('Select up to five minutes of available footage.')
  if not export_lock.acquire(False):
    raise ValueError('Another export is running. Retry shortly.')
  temp = output.with_suffix('.part')
  try:
    if shutil.disk_usage(ROOT).free < RESERVE + 512*1024**2:
      raise ValueError('Low space. Delete saved clips first.')
    with ExitStack() as stack:
      spans = []
      base = 0
      for p in parts:
        if base < end and base+p['frames'] > start:
          f = stack.enter_context((ROOT/(p['id']+'.hevc')).open('rb'))
          frame, pos = max(k for k in p['keys'] if k[0] <= max(0, start-base))
          if not spans:
            actual = base+frame
          stop = next((b for n,b in p['keys'] if base+n >= end), p['size'])
          f.seek(pos)
          spans.append((f, stop-pos))
        base += p['frames']
      # The screenless service doesn't inherit the interactive venv PATH.
      ffmpeg = shutil.which('ffmpeg') or '/usr/local/venv/bin/ffmpeg'
      cmd = ['nice','-n','5',ffmpeg,'-nostdin','-loglevel','error','-y','-threads','1','-r',str(FPS),
             '-f','hevc','-i','pipe:0','-frames:v',str(end-actual),'-c:v','copy','-tag:v','hvc1']
      if faststart:
        cmd += ['-movflags', '+faststart']
      cmd += ['-f','mp4',str(temp)]
      with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        try:
          for f, left in spans:
            while left:
              buf = f.read(min(left, 128*1024))
              if not buf:
                raise ValueError('Recording incomplete.')
              proc.stdin.write(buf)
              left -= len(buf)
          proc.stdin.close()
        except BrokenPipeError:
          pass  # ffmpeg stops reading at the requested frame count
        if proc.wait() or temp.stat().st_size < 512:
          raise ValueError('Unable to package video.')
      temp.replace(output)
      return actual
  finally:
    temp.unlink(missing_ok=True)
    export_lock.release()


def guard(cfg, auto):
  if cfg != read(CONFIG) or (auto and (not cfg.get('wifi') or cfg['wifi'] not in dict(networks(True)))):
    raise ValueError('Waiting for selected Wi-Fi or updated settings.')


class Body:
  def __init__(self, f, cfg, auto):
    self.f, self.cfg, self.auto = f, cfg, auto
    self.check = 0

  def __len__(self):
    return os.fstat(self.f.fileno()).st_size

  def read(self, size=-1):
    if time.monotonic() >= self.check:
      guard(self.cfg, self.auto)
      if not self.auto and not Path(self.f.name).with_suffix('.job').exists():
        raise ValueError('Upload cancelled.')
      self.check = time.monotonic()+2
    return self.f.read(min(size, 131072) if size > 0 else 131072)


def upload(path, name, cfg, target, auto):
  guard(cfg, auto)
  with path.open('rb') as f, requests.Session() as session:
    session.trust_env = False
    body = Body(f, cfg, auto)
    headers = {'Content-Length':str(len(body)), 'Content-Type':'video/mp4'}
    if target == 'custom':
      u = endpoint(cfg['url'])
      ip = socket.getaddrinfo(u.hostname, 443, type=socket.SOCK_STREAM)[0][4][0]
      if not ipaddress.ip_address(ip).is_global:
        raise ValueError('Use a public upload host.')
      headers.update({'Host':u.hostname, 'X-Filename':name})
      if cfg.get('bearer'):
        headers['Authorization'] = 'Bearer '+cfg['bearer']
      with urllib3.HTTPSConnectionPool(ip, server_hostname=u.hostname, assert_hostname=u.hostname) as pool:
        res = pool.urlopen('PUT', (u.path or '/') + ('?'+u.query if u.query else ''), headers=headers, body=body,
                           retries=False, redirect=False, preload_content=False, timeout=30)
        res.close()
        if not 200 <= res.status < 300:
          raise ValueError(f'Custom destination returned HTTP {res.status}.')
      return
    auth = {k:cfg[k] for k in PRIVATE[:3]}
    auth['grant_type'] = 'refresh_token'
    opts = dict(timeout=30, allow_redirects=False)
    token = session.post('https://oauth2.googleapis.com/token', data=auth, **opts)
    token.raise_for_status()
    meta = {'name':name}
    if cfg.get('folder'):
      meta['parents'] = [cfg['folder']]
    init = session.post('https://www.googleapis.com/upload/drive/v3/files?uploadType=resumable', json=meta,
                        headers={'Authorization':'Bearer '+token.json()['access_token'], 'X-Upload-Content-Type':'video/mp4',
                                 'X-Upload-Content-Length':str(len(body))}, **opts)
    init.raise_for_status()
    url = init.headers['Location']
    if endpoint(url).hostname != 'www.googleapis.com':
      raise ValueError('Unexpected Drive upload host.')
    result = session.put(url, data=body, headers=headers, **opts)
    if result.status_code not in (200,201):
      raise ValueError(f'Drive returned HTTP {result.status_code}.')


def step():
  cfg = read(CONFIG)
  for job in sorted(ROOT.glob('clip-*.job')):
    target = read(job).get('target')
    if not ready(cfg, target):
      raise ValueError('Configure the queued destination or cancel the upload.')
    path = job.with_suffix('.mp4')
    upload(path, path.name, cfg, target, False)
    job.with_suffix('.sent').touch()
    job.unlink(missing_ok=True)
    return 'Clip uploaded'
  if not cfg.get('wifi'):
    return None
  guard(cfg, True)
  for s in segments(ROOT):
    marker = ROOT/(s['id']+'.sent')
    if not s['closed'] or marker.exists() or s['start'] < cfg['since']:
      continue
    path = ROOT/'auto.mp4'
    try:
      export([s], 0, s['frames'], path)
      upload(path, f"road-{int(s['start'])}-{s['id']}.mp4", cfg, cfg['target'], True)
      marker.touch()
      return 'Recording uploaded'
    finally:
      path.unlink(missing_ok=True)


def worker():
  ROOT.mkdir(parents=True, mode=0o700, exist_ok=True)
  for pattern in ('preview-*.mp4', '*.part', 'auto.mp4'):
    for leftover in ROOT.glob(pattern):
      leftover.unlink(missing_ok=True)
  while True:
    wake.clear()
    try:
      status = step()
      if status:
        save(ROOT/'status.json', dict(message=status, time=time.time()))
        continue
      delay = 15
    except Exception as exc:
      msg = str(exc) if type(exc) is ValueError else 'Upload failed. Check network and credentials.'
      save(ROOT/'status.json', dict(message=msg, time=time.time()))
      delay = 60
    wake.wait(delay)


def configure(data):
  from openpilot.common.params import Params
  with settings_lock:
    cfg = read(CONFIG)
    if data.get('action') == 'keys':
      updates = data.get('values')
      if not isinstance(updates, dict):
        abort(400)
      for key, val in updates.items():
        if key not in PRIVATE + MAP_KEYS or not isinstance(val, str) or len(val)>4096 or not val.isascii():
          abort(400)
        if val and (not val.isprintable() or ' ' in val):
          raise ValueError('Remove spaces and control characters.')
        if key == 'url' and val:
          endpoint(val)
      for key, val in updates.items():
        if key in MAP_KEYS:
          Params().put(key, val)
        else:
          cfg[key] = val
      if not ready(cfg, cfg.get('target')):
        cfg['wifi'] = ''
    else:
      wifi, target, minutes = data.get('wifi'), data.get('target'), data.get('minutes')
      if minutes not in MODES or target not in ('drive','custom') or not isinstance(wifi,str):
        abort(400)
      if wifi and (wifi not in dict(networks()) or not ready(cfg, target)):
        raise ValueError('Select a saved network and configure the destination first.')
      if wifi and not cfg.get('wifi'):
        cfg['since'] = time.time()
      cfg.update(minutes=minutes, wifi=wifi, target=target)
    save(CONFIG, cfg)
    wake.set()


def register(app, address, paired):
  @app.get('/dashcam')
  @app.get('/integrations')
  def dash_page():
    return render_template('dashcam.html', paired=paired(), keys=request.path=='/integrations', maps=MAP_KEYS)

  @app.get('/dashcam/video/<name>')
  def download_clip(name):
    if not paired() or not re.fullmatch('clip-[0-9a-f]{16}', name):
      abort(403)
    path = ROOT/(name+'.mp4')
    if not path.exists():
      abort(404)
    return send_file(path, mimetype='video/mp4', as_attachment='download' in request.args)

  @app.post('/dashcam')
  def dash_action():
    if not paired() or request.headers.get('Origin') != f'https://{address}:8443' or not request.is_json:
      abort(403)
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
      abort(400)
    ROOT.mkdir(parents=True,mode=0o700,exist_ok=True)
    action = data.get('action')
    try:
      cfg = read(CONFIG)
      if action == 'state':
        from openpilot.common.params import Params
        params = Params()
        return jsonify(minutes=cfg.get('minutes',60), wifi=cfg.get('wifi',''), target=cfg.get('target','drive'),
                       networks=dict(networks()), active=dict(networks(True)), configured=[k for k in PRIVATE if cfg.get(k)] +
                       [k for k in MAP_KEYS if (params.get(k) or b'').strip()], status=read(ROOT/'status.json'))
      if action == 'list':
        return jsonify(parts=[{k:s[k] for k in ('id','run','start','frames','closed')} for s in segments(ROOT)],
                       clips=[dict(name=p.stem, time=p.stat().st_mtime, queued=read(p.with_suffix('.job')).get('target'),
                                   sent=p.with_suffix('.sent').exists()) for p in ROOT.glob('clip-*.mp4')],
                       status=read(ROOT/'status.json'), free=shutil.disk_usage(ROOT).free)
      if action in ('settings','keys'):
        configure(data)
      elif action in ('cut','preview'):
        parts = [s for s in segments(ROOT) if s['run']==data.get('run') and s['id']>=str(data.get('first'))]
        if not parts or parts[0]['id'] != data.get('first'):
          raise ValueError('Footage expired. Refresh your timeline.')
        start,end = data.get('start'),data.get('end')
        if type(start)!=int or type(end)!=int:
          abort(400)
        if action == 'preview':
          preview = ROOT/('preview-'+secrets.token_hex(8)+'.mp4')
          try:
            export(parts, start, min(end, start+6*FPS), preview)
            return send_file(preview, mimetype='video/mp4', conditional=False)
          finally:
            preview.unlink(missing_ok=True)
        name = 'clip-'+secrets.token_hex(8)
        actual = export(parts,start,end,ROOT/(name+'.mp4'))
        return jsonify(name=name, start=actual)
      elif action in ('upload','delete','cancel'):
        name = data.get('name')
        if not isinstance(name,str) or not re.fullmatch('clip-[0-9a-f]{16}',name) or not (ROOT/(name+'.mp4')).exists():
          abort(404)
        job = ROOT/(name+'.job')
        if action == 'delete':
          if job.exists():
            raise ValueError('Cancel the queued upload first.')
          (ROOT/(name+'.mp4')).unlink()
          (ROOT/(name+'.sent')).unlink(missing_ok=True)
        elif action == 'cancel':
          job.unlink(missing_ok=True)
        else:
          target = data.get('target')
          if not ready(cfg, target):
            raise ValueError('Set up this destination in API settings first.')
          save(job, dict(target=target))
          wake.set()
      else:
        abort(400)
      return jsonify(ok=True)
    except ValueError as exc:
      return jsonify(error=str(exc) if type(exc) is ValueError else 'Invalid settings.'),400
    except (OSError,subprocess.SubprocessError):
      return jsonify(error='Storage or Wi-Fi unavailable. Refresh and retry.'),503
