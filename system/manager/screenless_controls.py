"""Owner-authorized dashboard settings. No vehicle commands or reboot routes."""
import hashlib
import json
from pathlib import Path
import secrets
import threading
import time

from openpilot.tools.orange_pi.shadow.state import SETTING, Store

COOKIE = '__Host-ragepilot-settings'
MODELS = '/ragepilot/models'
CONTROLS = '/ragepilot/controls'
# Most settings are read live and save immediately. These change the speed target,
# lead or launch state at once, so they apply when cruise disengages.
WHEN_DISENGAGED = frozenset(('speed_limit_controller', 'matched_lead_prediction', 'responsive_takeoff', 'improved_stop_and_go'))
# This one changes the steering calculation and waits for steering to go inactive.
WHEN_NOT_STEERING = frozenset(('live_steering_delay',))
BOOT = Path('/proc/sys/kernel/random/boot_id')


def neighbor(address):
  for row in Path('/proc/net/arp').read_text().splitlines()[1:]:
    fields = row.split()
    if len(fields) == 6 and fields[0] == address and fields[2] == '0x2' and fields[5] == 'wlan0':
      return fields[3]
  return None


class PhoneSettings:
  def __init__(self, fleet, offroad, cruise_off, directory=Path('/data/ragepilot-hal'), *, idle=None, shadow=None):
    self.fleet, self.offroad, self.cruise_off = fleet, offroad, cruise_off
    # Returns fresh (cruise disengaged, steering also inactive) confirmations.
    self.idle = idle or (lambda: (cruise_off(), cruise_off()))
    self.shadow = shadow if shadow is not None else Store()
    self.devices = directory / 'remembered-phones.json'
    self.grant = directory / 'settings-once.json'
    self.key = directory / 'settings-phone.json'
    self.lock = threading.Lock()
    self.pending = {}
    self.error = ''

  def remember(self, mac):
    # Called only for an approved enrollment, under the pairing lock.
    digest = hashlib.sha256(mac.lower().encode()).hexdigest()
    devices = set(json.loads(self.devices.read_text())) if self.devices.exists() else set()
    devices.add(digest)
    tmp = self.devices.with_suffix('.tmp')
    tmp.write_text(json.dumps(sorted(devices)))
    tmp.chmod(0o600)
    tmp.replace(self.devices)

  def recognized(self, address):
    try:
      mac = neighbor(address)
      if not mac or mac == '00:00:00:00:00:00':
        return False
      return hashlib.sha256(mac.lower().encode()).hexdigest() in json.loads(self.devices.read_text())
    except (OSError, ValueError, TypeError):
      return False

  def paired(self, token):
    if not token or len(token) != 64 or not token.isascii():
      return False
    try:
      key = json.loads(self.key.read_text())
      return (key['issued'] <= time.time() < key['issued'] + 30*86400 and
              secrets.compare_digest(key['digest'], hashlib.sha256(token.encode()).hexdigest()))
    except (OSError, ValueError, KeyError, TypeError):
      return False

  def claim(self, address):
    # Only a local operator can grant a single browser a short enrollment window.
    with self.lock:
      try:
        grant = json.loads(self.grant.read_text())
        if not (grant['address'] == address and grant['boot'] == BOOT.read_text().strip() and
                0 < grant['until'] - time.monotonic() <= 900 and grant['mac'] and grant['mac'] == neighbor(address)):
          return None
        self.remember(grant['mac'])
        self.grant.unlink()
        token = secrets.token_hex(32)
        tmp = self.key.with_suffix('.tmp')
        tmp.write_text(json.dumps(dict(digest=hashlib.sha256(token.encode()).hexdigest(), issued=time.time())))
        tmp.replace(self.key)
        return token
      except (OSError, ValueError, KeyError, TypeError):
        return None

  def applies_now(self, key):
    if self.offroad():
      return True
    if key in WHEN_DISENGAGED:
      return self.idle()[0]
    if key in WHEN_NOT_STEERING:
      return self.idle()[1]
    return True

  def save(self, change):
    if self.offroad():
      return self.fleet.cockpit_controls(change, device=True)
    return self.fleet.cockpit_controls(change, device=True, live=True)

  def tick(self):
    if not self.pending:
      return
    with self.lock:
      for key in [k for k in self.pending if self.applies_now(k)]:
        value = self.pending.pop(key)
        try:
          self.save({key: value})
        except (ValueError, OSError):
          self.error = 'Could not save a waiting setting. Choose it again.'

  def handle(self, path, change=None):
    from flask import jsonify
    with self.lock:
      if path == MODELS:
        if change is not None:
          return jsonify(error='Use the model reboot confirmation.'), 403
        data = self.fleet.get_ragepilot_models()
        return jsonify(screenless=True, model_reboot=True, **{k:data[k] for k in ('models','selected','randomizer')})
      state = self.fleet.cockpit_controls(device=True)
      if change is not None:
        if type(change) is not dict or len(change) != 1 or not set(change) <= state['values'].keys() | {SETTING}:
          return jsonify(error='Choose one setting.'), 400
        key, value = next(iter(change.items()))
        try:
          if key == SETTING:
            try:
              self.shadow.select(value)
            except OSError:
              return jsonify(error='Could not save Pi review mode.'), 503
          elif self.applies_now(key):
            # controlsd still owns the MAIN-off handoff for a saved steering mode.
            state = self.save(change)
            self.pending.pop(key, None)
          elif type(value) is not bool:
            return jsonify(error='Choose On or Off.'), 400
          elif value == state['values'][key]:
            self.pending.pop(key, None)
          else:
            self.pending[key] = value
        except ValueError as e:
          return jsonify(error=str(e)), 400
        self.error = ''
      # The worker and phone use one on-device preference, independent of driving Params.
      shadow = self.shadow.status()
      state.update(shadow=shadow, values={**state['values'], SETTING: shadow['mode']})
      state.update(screenless=True, steering_preference='steering_mode' in state['values'], writable=self.offroad(),
                   live=True, staging=self.cruise_off(), queued=dict(self.pending), notice=self.error)
      return jsonify(state)
