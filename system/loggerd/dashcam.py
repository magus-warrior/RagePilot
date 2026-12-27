"""Single writer for the main road encoder. Never buffer a segment in RAM."""
import json
import os
from pathlib import Path
import secrets
import shutil
import tempfile
import time

ROOT = Path('/data/ragepilot/dashcam')
FPS = 20
MODES = (30, 60, 90, 120)
RESERVE = 6 * 1024**3


def save(path, data):
  with tempfile.NamedTemporaryFile(dir=path.parent, mode='w', delete=False) as f:
    json.dump(data, f)
  os.replace(f.name, path)


def read(path):
  try:
    return json.loads(path.read_text())
  except FileNotFoundError:
    return {}


def segments(root):
  return [s for p in sorted(root.glob('*.idx')) if (s := read(p))]


def prune(root, entries, incoming=0):
  limit = read(root/'settings.json').get('minutes', 60) * 60 * FPS
  total = incoming + sum(s['frames'] for s in entries)
  while entries and (total > limit or shutil.disk_usage(root).free < RESERVE):
    old = entries.pop(0)
    total -= old['frames']
    for suffix in ('.idx', '.hevc', '.sent'):
      (root/(old['id'] + suffix)).unlink(missing_ok=True)
  return shutil.disk_usage(root).free >= RESERVE


class Recorder:
  def __init__(self, root):
    self.root = root
    root.mkdir(mode=0o700, parents=True, exist_ok=True)
    self.entries = segments(root)
    self.number = int(self.entries[-1]['id']) if self.entries else 0
    for path in root.glob('*.hevc'):
      if not path.with_suffix('.idx').exists():
        path.unlink()
    for s in self.entries:
      if not s['closed']:
        s['closed'] = True
        save(root/(s['id']+'.idx'), s)
    prune(root, self.entries)
    self.run = secrets.token_hex(6)
    self.file = None
    self.header = b''
    self.last = None
    self.retry = 0

  def publish(self, closed=False):
    self.file.flush()
    self.info.update(size=self.file.tell(), closed=closed)
    save(self.root/(self.info['id']+'.idx'), self.info)

  def close(self):
    if self.file:
      try:
        self.publish(True)
        self.entries.append(self.info)
      finally:
        self.file.close()
        self.file = None

  def push(self, packet):
    idx = packet.idx
    if self.last is not None and idx.encodeId != self.last + 1:
      self.close()
      self.run = secrets.token_hex(6)
    self.last = idx.encodeId
    key = bool(idx.flags & 8)
    if key:
      self.header = packet.header or self.header
      if self.file and self.info['frames'] >= FPS * 60:
        self.close()
    if not self.file:
      if not key or not self.header or time.monotonic() < self.retry:
        return
      if not prune(self.root, self.entries, FPS * 60):
        self.retry = time.monotonic() + 10
        return
      self.number += 1
      name = f'{self.number:012d}'
      self.file = (self.root/(name+'.hevc')).open('xb')
      self.info = dict(id=name, run=self.run, start=time.time(), frames=0, keys=[])
    s = self.info
    if key:
      s['keys'].append((s['frames'], self.file.tell()))
      self.file.write(self.header)
    self.file.write(packet.data)
    s['frames'] += 1
    if s['frames'] % FPS == 0:
      self.publish()


def main():
  from cereal import log
  import msgq
  os.nice(10)
  sock = msgq.sub_sock('roadEncodeData')
  recorder = Recorder(ROOT)
  try:
    while True:
      raw = sock.receive()
      if raw:
        with log.Event.from_bytes(raw) as event:
          recorder.push(event.roadEncodeData)
  finally:
    recorder.close()


if __name__ == '__main__':
  main()
