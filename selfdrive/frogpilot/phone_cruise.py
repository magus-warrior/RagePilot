"""One-shot MAX changes. No engagement, CAN commands or recurring setpoint."""
import math
import os
import socket
import struct
import time

from openpilot.common.conversions import Conversions as CV
from openpilot.selfdrive.controls.lib.drive_helpers import V_CRUISE_MIN, V_CRUISE_MAX, toyota_sign_controls_max

ADDRESS = b'\0ragepilot.cruise'
COMMAND = struct.Struct('!Qd')
REPLY = struct.Struct('!Qddd')
CREDENTIALS = struct.Struct('3i')
WINDOW = 8.


def exchange(ticket=0, target=0., address=ADDRESS):
  """Called only by the paired TLS service. Never retry an uncertain write."""
  with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as client:
    client.settimeout(.3)
    client.bind('')
    client.connect(address)
    client.send(COMMAND.pack(ticket, target))
    nonce, current, low, high = REPLY.unpack(client.recv(REPLY.size))
    return dict(ticket=str(nonce), current=current, low=low, high=high)


class PhoneCruise:
  def __init__(self, address=ADDRESS):
    self.channel = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.channel.setblocking(False)
    self.channel.setsockopt(socket.SOL_SOCKET, socket.SO_PASSCRED, 1)
    self.channel.bind(address)
    self.ticket = 0
    self.ready_at = 0.
    self.previous = None

  def update(self, helper, cs, active, toggles, sign, now):
    current = helper.v_cruise_kph
    # Invalidate the displayed choices on any driver input, new zone or
    # interruption, even if MAX returns to the same number before submission.
    automatic = toyota_sign_controls_max(helper.CP, toggles)
    stock = cs.cruiseState.speed * CV.MS_TO_KPH
    manual = (not toggles.speed_limit_controller and helper.CP.carName == 'toyota' and helper.CP.pcmCruise
              and helper.CP.openpilotLongitudinalControl and current <= stock <= V_CRUISE_MAX
              and helper.pcm_limit_max_kph is None)
    if manual:
      sign = None
    snapshot = (current, sign, cs.cruiseState.speed, automatic)
    if (not active or not cs.canValid or not cs.cruiseState.available or not cs.cruiseState.enabled
        or cs.cruiseState.standstill or cs.standstill or not math.isfinite(cs.vEgo) or cs.vEgo < 2 or cs.gasPressed or cs.brakePressed
        or cs.buttonEvents or any(helper.button_timers.values()) or not (automatic or manual)
        or not V_CRUISE_MIN <= current <= V_CRUISE_MAX or (automatic and helper.pcm_limit_max_kph != current)
        or snapshot != self.previous):
      self.ticket = 0
      self.ready_at = now + 1.
    self.previous = snapshot
    try:
      data, credentials, flags, peer = self.channel.recvmsg(COMMAND.size, socket.CMSG_SPACE(CREDENTIALS.size))
      if (not peer or flags or len(data) != COMMAND.size or
          not any(level == socket.SOL_SOCKET and kind == socket.SCM_CREDENTIALS and CREDENTIALS.unpack(value)[1] == os.getuid()
                  for level, kind, value in credentials)):
        return
      ticket, target = COMMAND.unpack(data)
      result = (0, 0., 0., 0.)
      if now >= self.ready_at:
        step = 5 * CV.MPH_TO_KPH + .1
        low = max(V_CRUISE_MIN, current - step)
        ceiling = stock if manual else (max(current, sign[1]) if sign else current)
        high = min(V_CRUISE_MAX, current + step, ceiling)
        if ticket == 0 and target == 0:
          self.ticket = time.monotonic_ns()
          self.expires = now + WINDOW
          result = (self.ticket, current, low, high)
        elif ticket == self.ticket and ticket and now < self.expires and low <= target <= high:
          self.ticket = 0
          self.ready_at = now + 1.
          helper.v_cruise_kph = helper.v_cruise_cluster_kph = target
          if manual:
            helper.manual_max_kph = target
          else:
            helper.pcm_limit_max_kph = target
          result = (ticket, target, 0., 0.)
      self.channel.sendto(REPLY.pack(*result), peer)
    except (OSError, struct.error):
      # Empty nonblocking socket or a client that has already gone away.
      return
