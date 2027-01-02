"""One private preference and an expiring worker report for the paired cockpit."""
from __future__ import annotations

import json
import os
import re
import secrets
import stat
import tempfile
import time
from pathlib import Path

from ..device.vision.spec import AGE_NS

SETTING = 'apex_shadow'
OFF = ('off', '')
LOG_BYTES = 2 * 1024 * 1024
PREFS = Path('/data/ragepilot-vision')
RUNTIME = Path('/dev/shm/ragepilot-apex')


def now_ns():
  return time.clock_gettime_ns(time.CLOCK_BOOTTIME)


def safe_directory(folder):
  folder.mkdir(mode=0o700, exist_ok=True)
  meta = folder.lstat()
  if not stat.S_ISDIR(meta.st_mode) or meta.st_uid != os.getuid() or meta.st_mode & 0o077:
    raise PermissionError('Expected a private Apex Vision directory')


def load(path, limit=2048):
  with os.fdopen(os.open(path, os.O_NOFOLLOW | os.O_RDONLY | os.O_NONBLOCK), 'rb') as f:
    meta = os.fstat(f.fileno())
    if not stat.S_ISREG(meta.st_mode) or meta.st_uid != os.getuid() or meta.st_size > limit:
      raise ValueError('Unexpected input file')
    value = json.loads(f.read(limit + 1))
    if type(value) is not dict:
      raise ValueError('Invalid record')
    return value


def save(path, data, durable=False):
  payload = json.dumps(data, separators=(',', ':'), allow_nan=False).encode()
  safe_directory(path.parent)
  fd, tmp = tempfile.mkstemp(dir=path.parent, prefix='.shadow-')
  try:
    with os.fdopen(fd, 'wb') as f:
      f.write(payload)
      if durable:
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    if durable:
      parent = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
      try:
        os.fsync(parent)
      finally:
        os.close(parent)
  finally:
    Path(tmp).unlink(missing_ok=True)


class Store:
  def __init__(self, prefs=PREFS, runtime=RUNTIME, clock=now_ns):
    self.prefs = prefs
    self.runtime = runtime
    self.clock = clock
    self.config = prefs / 'shadow.json'
    self.report = runtime / 'shadow.json'
    self.trace = prefs / 'shadow.jsonl'
    self.previous = prefs / 'shadow.previous.jsonl'

  def setting(self):
    try:
      record = load(self.config)
      mode, generation = record['mode'], record['generation']
      if (set(record) == {'version', 'mode', 'generation'} and type(record['version']) is int
          and record['version'] == 1 and mode in ('off', 'shadow')
          and type(generation) is str and re.fullmatch('[0-9a-f]{24}', generation)):
        return mode, generation
    except (KeyError, ValueError, OSError, RecursionError):
      pass
    return OFF

  def select(self, mode):
    if type(mode) is not str or mode not in ('off', 'shadow'):
      raise ValueError('Choose Off or Shadow. Vehicle commands are unavailable.')
    current = self.setting()
    if mode == current[0] and current != OFF:
      return current
    generation = secrets.token_hex(12)
    save(self.config, dict(mode=mode, generation=generation, version=1), durable=True)
    return mode, generation

  def status(self):
    mode, generation = self.setting()
    state = dict(mode=mode, active=False, controls=False, reason='off' if mode == 'off' else 'waiting_worker')
    if mode == 'off':
      return state
    try:
      report = load(self.report)
      now = self.clock()
      if (generation != report['generation'] or report.get('controls') is not False
          or type(report['updated_ns']) is not int or not 0 <= now - report['updated_ns'] < 1_000_000_000
          or type(report.get('reason')) is not str):
        return state
      if report['reason'] == 'estimate' and type(report.get('frame_ns')) is not int:
        return state
      state['active'] = True
      if report.get('frame_ns') is not None and not 0 <= now - report['frame_ns'] < AGE_NS:
        state['reason'] = 'stale'
        return state
      for name in ('reason', 'link', 'kind', 'range_m', 'estimate_mps2', 'count', 'lead', 'frame'):
        if name in report:
          state[name] = report[name]
      return state
    except (KeyError, ValueError, OSError, TypeError, RecursionError):
      return state

  def publish(self, generation, result):
    if self.setting() == ('shadow', generation):
      save(self.report, dict(result, generation=generation, updated_ns=self.clock()))

  def append(self, generation, event):
    # Never accumulate footage or write in a driving process. Only this worker writes the trace.
    data = json.dumps(event, separators=(',', ':'), allow_nan=False).encode() + b'\n'
    if len(data) > 2048 or self.setting() != ('shadow', generation):
      return
    safe_directory(self.prefs)
    try:
      if self.trace.lstat().st_size + len(data) > LOG_BYTES:
        self.trace.replace(self.previous)
    except FileNotFoundError:
      pass
    fd = os.open(self.trace, os.O_CREAT | os.O_APPEND | os.O_WRONLY | os.O_NOFOLLOW | os.O_NONBLOCK, 0o600)
    with os.fdopen(fd, 'ab') as stream:
      meta = os.fstat(fd)
      if not stat.S_ISREG(meta.st_mode) or meta.st_uid != os.getuid() or meta.st_nlink != 1:
        raise PermissionError('Expected a private regular trace')
      stream.write(data)
