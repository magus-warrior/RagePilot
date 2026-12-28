"""Per-sign 25 mph review shared by the planner and the paired cockpit."""
import json
import os
from pathlib import Path
import secrets
import time

from openpilot.common.conversions import Conversions as CV

ROOT = Path('/dev/shm/ragepilot-limit-review')
LIMIT = 25 * CV.MPH_TO_MS


def current():
  try:
    state = json.loads((ROOT / 'request').read_text())
    if 0 <= time.monotonic() - state['time'] < .8:
      return state
  except (OSError, ValueError, TypeError, KeyError):
    pass
  return None


def respond(token, choice):
  state = current()
  if not state or not isinstance(token, str) or state['id'] != token:
    return False
  if choice not in (('yes', 'no', 'offset') if state['mode'] == 'pending' else ('offset',)):
    return False
  try:
    with (ROOT / 'answer').open('x') as f:
      f.write(json.dumps([token, choice]))
    return True
  except OSError:
    return False


class LimitReview:
  def __init__(self):
    self.mode = None
    self.token = None
    self.published = 0.
    self.last_seen = 0.
    self.offset = 0.

  def clear(self):
    if self.mode is not None:
      self.mode = None
      for name in ('request', 'answer'):
        try:
          (ROOT / name).unlink(missing_ok=True)
        except OSError:
          pass

  def update(self, candidate, source, offset, enabled, memory):
    now = time.monotonic()
    if not enabled or (source != 'None' and round(candidate * CV.MS_TO_MPH) != 25):
      if self.mode == 'pending':
        memory.remove('SpeedLimitAccepted')
      self.clear()
      return None
    if source == 'None':
      if self.mode == 'pending':
        memory.remove('SpeedLimitAccepted')
        self.clear()
      elif now - self.last_seen > 1.:
        self.clear()
      return None
    if self.mode is None or now - self.last_seen > 1. or self.offset != offset:
      self.clear()
      self.token, self.mode = secrets.token_hex(16), 'pending'
      self.offset, self.published = offset, -1.
      memory.remove('SpeedLimitAccepted')
    self.last_seen = now
    if self.mode in ('pending', 'yes'):
      choice = None
      try:
        response = json.loads((ROOT / 'answer').read_text())
        (ROOT / 'answer').unlink(missing_ok=True)
        if isinstance(response, list) and len(response) == 2 and response[0] == self.token:
          choice = response[1]
      except (OSError, ValueError):
        pass
      if memory.get_bool('SpeedLimitAccepted'):
        memory.remove('SpeedLimitAccepted')
        if self.mode == 'pending' and choice is None:
          choice = 'yes'
      if choice == 'offset' or (self.mode == 'pending' and choice in ('yes','no')):
        self.mode, self.token, self.published = choice, secrets.token_hex(16), -1.
      if now - self.published >= .2:
        try:
          ROOT.mkdir(mode=0o700, exist_ok=True)
          if self.mode == 'pending' or (self.mode == 'yes' and offset != 0):
            state = dict(id=self.token, mode=self.mode, time=now, offset=round(offset * CV.MS_TO_MPH, 1))
            tmp = ROOT / 'request.tmp'
            tmp.write_text(json.dumps(state, allow_nan=False))
            os.replace(tmp, ROOT / 'request')
          else:
            (ROOT / 'request').unlink(missing_ok=True)
          self.published = now
        except (OSError, ValueError):
          pass
    return self.mode
