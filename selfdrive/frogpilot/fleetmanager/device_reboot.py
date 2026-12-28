"""Short-lived, paired HTTPS confirmation for a device reboot with controls disengaged."""
import secrets
import threading
import time

from flask import jsonify, request

from openpilot.selfdrive.frogpilot import model_reboot


def ready(sm, now, params, shared):
  def fresh(name, age):
    return (sm.alive[name] and sm.valid[name] and 0 <= now-sm.recv_time[name] <= age and
            0 <= now-sm.logMonoTime[name]*1e-9 <= age)

  if not all(fresh(name, 1.5) for name in ('managerState', 'deviceState', 'pandaStates')) or not sm['pandaStates']:
    return False, 'Waiting for fresh device and ignition status.'
  if any(params.get_bool(key) for key in ('IsEngaged', 'DoReboot', 'DoShutdown', 'DoUninstall')):
    return False, 'Device busy. Disengage controls and try again.'
  ignition = any(p.ignitionLine or p.ignitionCan for p in sm['pandaStates'])
  if not ignition and not sm['deviceState'].started:
    # A detached, bench-powered unit has no car or cruise subscriptions.
    # Require affirmative offroad flags and silent CAN on every bus.
    quiet = all(bus.totalRxCnt == bus.totalTxCnt == 0 for panda in sm['pandaStates']
                for bus in (panda.canState0, panda.canState1, panda.canState2))
    if (quiet and params.get('IsOffroad') == b'1' and params.get('IsOnroad') == b'0' and
        not shared.get_bool('IsOnroad') and not any(sm.alive[s] for s in (*model_reboot.SERVICES, 'carState'))):
      return True, 'Offroad device confirmed.'
    return False, 'Waiting for confirmed offroad state.'
  if not ignition or not sm['deviceState'].started or not params.get_bool('IsOnroad') or params.get_bool('IsOffroad'):
    return False, 'Waiting for a stable driving state.'
  # Cruise MAIN must be off. Always-on lateral can remain active
  # independently, so verify the command streams as well.
  return model_reboot.disengagement_snapshot(sm, now, params)


def confirm():
  from cereal import messaging
  from openpilot.common.params import Params
  control = model_reboot.coordinator()
  shared = Params('/dev/shm/params')
  sm = messaging.SubMaster(['deviceState', 'managerState', 'pandaStates', 'carState', *model_reboot.SERVICES], poll='pandaStates')
  # Use the same single-request coordinator and stable-time test as the
  # model picker, with no delayed or background reboot after a failed check.
  with control.lock:
    control.submit_device(start_thread=False)
    generation = control.generation
    try:
      deadline = time.monotonic() + 4
      while time.monotonic() < deadline:
        sm.update(100)
        now = time.monotonic()
        ok, message = ready(sm, now, control.params, shared)
        if not control.step(generation, ok, message, now):
          state = control.status()
          if state['state'] == 'rebooting':
            return state
          raise ValueError(state['message'])
      raise ValueError(message if not ok else 'Device state changed. Confirm again.')
    finally:
      if control.status()['pending']:
        control.cancel(device_only=True)


def register(app, paired):
  lock = threading.Lock()
  pending = {}

  @app.post('/ragepilot/device-reboot')
  def device_reboot():
    if (not request.is_secure or request.headers.get('Origin') != request.host_url.rstrip('/') or
        not request.is_json or not request.content_length or request.content_length > 256 or not paired()):
      return jsonify(error='Use your paired HTTPS app.'), 403
    data = request.get_json(silent=True)
    with lock:
      if data == {'action':'review'}:
        ticket = secrets.token_hex(16)
        pending.update(ticket=ticket, until=time.monotonic()+30)
        return jsonify(ticket=ticket)
      if not isinstance(data, dict) or set(data) != {'confirm'} or not isinstance(data['confirm'], str):
        return jsonify(error='Review the device reboot first.'), 400
      if (time.monotonic() >= pending.get('until', 0) or not data['confirm'].isascii() or
          not secrets.compare_digest(data['confirm'], pending['ticket'])):
        return jsonify(error='Confirmation expired. Tap Reboot again.'), 409
      pending.clear()
    try:
      return jsonify(confirm()), 202
    except ValueError as exc:
      return jsonify(error=str(exc)), 409
    except Exception:
      return jsonify(error='Could not verify device state. Check the device.'), 503
