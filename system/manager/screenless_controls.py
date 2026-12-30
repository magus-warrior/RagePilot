"""Owner-authorized dashboard settings. No vehicle commands or reboot routes."""
import hashlib
import json
from pathlib import Path
import secrets
import threading
import time

COOKIE = '__Host-ragepilot-settings'
MODELS = '/ragepilot/models'
CONTROLS = '/ragepilot/controls'
BOOT = Path('/proc/sys/kernel/random/boot_id')


def neighbor(address):
  for row in Path('/proc/net/arp').read_text().splitlines()[1:]:
    fields = row.split()
    if len(fields) == 6 and fields[0] == address and fields[2] == '0x2' and fields[5] == 'wlan0':
      return fields[3]
  return None


class PhoneSettings:
  def __init__(self, fleet, offroad, cruise_off, directory=Path('/data/ragepilot-hal')):
    self.fleet, self.offroad, self.cruise_off = fleet, offroad, cruise_off
    self.devices = directory / 'remembered-phones.json'
    self.grant = directory / 'settings-once.json'
    self.key = directory / 'settings-phone.json'
    self.lock = threading.Lock()
    self.pending = None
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

  def tick(self):
    if self.pending is None:
      return
    with self.lock:
      if self.pending is None:
        return
      if time.monotonic() >= self.deadline:
        self.pending = None
        self.error = 'Speed controller selection expired. No change saved.'
      elif self.offroad():
        value, self.pending = self.pending, None
        try:
          self.fleet.cockpit_controls({'speed_limit_controller':value})
        except (ValueError, OSError):
          self.error = 'Could not save the speed controller preference.'

  def handle(self, path, change=None):
    from flask import jsonify
    with self.lock:
      if path == MODELS:
        if change is not None:
          return jsonify(error='Use the model reboot confirmation.'), 403
        data = self.fleet.get_ragepilot_models()
        return jsonify(screenless=True, model_reboot=True, **{k:data[k] for k in ('models','selected','randomizer')})
      state = self.fleet.cockpit_controls(device=True)
      key = 'speed_limit_controller'
      if change is not None:
        if len(change) != 1 or not set(change) <= state['values'].keys():
          return jsonify(error='Choose one setting.'), 400
        if self.offroad():
          try:
            state = self.fleet.cockpit_controls(change, device=True)
          except ValueError as e:
            return jsonify(error=str(e)), 400
          if key in change:
            self.pending = None
        elif 'steering_mode' in change:
          # Only persist the preference. controlsd owns the MAIN-off handoff.
          from openpilot.selfdrive.frogpilot.fleetmanager import device_settings
          try:
            device_settings.write(self.fleet.params, 'steering_mode', change['steering_mode'])
          except ValueError as e:
            return jsonify(error=str(e)), 400
          state = self.fleet.cockpit_controls(device=True)
        elif key in change and type(change[key]) is bool and self.cruise_off():
          self.pending = change[key] if change[key] != state['values'][key] else None
          self.deadline = time.monotonic() + 600
        else:
          return jsonify(error='Turn cruise MAIN off or wait for offroad mode.'), 409
        self.error = ''
      state.update(screenless=True, steering_preference='steering_mode' in state['values'], writable=self.offroad(), staging=self.cruise_off(),
                   queued={key:self.pending} if self.pending is not None else {}, notice=self.error)
      return jsonify(state)
