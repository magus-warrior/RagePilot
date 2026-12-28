"""Use normal hardwared and manager transitions for screenless operation."""
import os
import signal
import sys
import time
from contextlib import closing
from pathlib import Path

# Keep background updates, phone commands, the panel and remote services out of
# the maintenance image. The normal launcher and its hardware profile are separate.
PROCESSES = frozenset("""
  pandad hardwared toad_diagnostics cockpit window_service camerad encoderd road_dashcam
  pigeond ubloxd
  sensord locationd calibrationd paramsd torqued card controlsd plannerd radard
  frogpilot_process modeld classic_modeld tinygrad_modeld toad_modeld
  navmodeld toad_lagd
""".split())


def checked_serial(require_bench=False):
  """Match the attached USB Panda without Panda.__init__, resets or firmware writes."""
  import usb1
  from panda import Panda, FW_PATH

  with usb1.USBContext() as ctx:
    devices = [d for d in ctx.getDeviceList(skip_on_error=True) if d.getVendorID() == 0xbbaa]
    if len(devices) != 1 or devices[0].getProductID() != 0xddcc:
      raise RuntimeError("Expected one running USB Panda")
    with closing(devices[0].open()) as h:
      def read(request, length):
        return bytes(h.controlRead(Panda.REQUEST_IN, request, 0, 0, length, timeout=1000))
      hw = read(0xc1, 64)
      if hw not in Panda.F4_DEVICES and hw not in Panda.H7_DEVICES:
        raise RuntimeError("Unrecognized Panda hardware")
      filename = 'panda.bin.signed' if hw in Panda.F4_DEVICES else 'panda_h7.bin.signed'
      if read(0xd3, 64) + read(0xd4, 64) != Panda.get_signature_from_firmware(Path(FW_PATH) / filename):
        raise RuntimeError("Panda firmware differs. No firmware changes made.")
      if tuple(read(0xdd, 3)) != (Panda.HEALTH_PACKET_VERSION, Panda.CAN_PACKET_VERSION, Panda.CAN_HEALTH_PACKET_VERSION):
        raise RuntimeError("Incompatible Panda protocol")
      if require_bench:
        health = Panda.HEALTH_STRUCT.unpack(read(0xd2, Panda.HEALTH_STRUCT.size))
        if any(health[7:12]):
          raise RuntimeError("Install only on a disconnected, fault-free bench Panda")
      serial = devices[0].getSerialNumber()
      if not serial:
        raise RuntimeError("Missing Panda serial")
      return serial


def ready(sm):
  return (sm.alive['deviceState'] and sm.valid['deviceState'] and sm['deviceState'].started and
          sm.alive['pandaStates'] and sm.valid['pandaStates'] and
          any(p.ignitionLine or p.ignitionCan for p in sm['pandaStates']))


def prepare():
  from openpilot.selfdrive.frogpilot.frogpilot_variables import FrogPilotVariables, get_frogpilot_toggles
  from openpilot.selfdrive.toad_modeld.artifact import is_modern_model, installed

  FrogPilotVariables().update(holiday_theme="stock", started=False, boot_run=True)
  settings = get_frogpilot_toggles()
  if is_modern_model(settings) and not installed(settings.model):
    raise RuntimeError("Selected model is unavailable")
  return settings


def wait_for_preview():
  import subprocess
  # The web process sees the ignition edge and releases its preview children.
  for _ in range(60):
    if subprocess.run(["pgrep", "-x", "camerad|encoderd"], stdout=subprocess.DEVNULL).returncode == 1:
      return
    time.sleep(.1)
  raise RuntimeError("Road camera still held by another process")


def main():
  from openpilot.common.params import Params, ParamKeyType
  from openpilot.system.manager import manager
  from openpilot.system.manager.process import NativeProcess
  from openpilot.system.manager.process_config import managed_processes, always_run

  if not Path('/data/ragepilot-lite').is_file():
    raise RuntimeError('Missing /data/ragepilot-lite')
  check = sys.argv[1:] == ['--check']
  serial = checked_serial(require_bench=check)
  settings = prepare()
  print('Screenless manager: observer=%s, model' % (os.getenv('RAGEPILOT_OBSERVER') == '1'), settings.model, flush=True)
  if os.getenv("NOBOARD") is not None or os.getenv("BLOCK"):
    raise RuntimeError("Refusing a partial screenless stack")
  managed_processes['pandad'] = NativeProcess('pandad', 'selfdrive/pandad', ['./pandad', serial], always_run)
  managed_processes['cockpit'] = NativeProcess('cockpit', '.', ['python3', '-u', '-m', 'openpilot.system.manager.headless', 'serve'], always_run)
  managed_processes['window_service'] = NativeProcess('window_service', '.', ['python3', '-u', '-m', 'openpilot.selfdrive.frogpilot.window_control.server'], always_run)
  if check:
    print('Panda firmware, protocol and model configuration OK')
    return
  params = Params()
  params.clear_all(ParamKeyType.CLEAR_ON_MANAGER_START)
  params.clear_all(ParamKeyType.CLEAR_ON_ONROAD_TRANSITION)
  params.clear_all(ParamKeyType.CLEAR_ON_OFFROAD_TRANSITION)
  manager.params_memory.put_bool('IsOnroad', False)
  os.environ['RAGEPILOT_DISPLAY_ROUTE'] = '1'
  for name in PROCESSES:
    if managed_processes[name].enabled:
      managed_processes[name].prepare()
  signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
  try:
    manager.manager_thread(screenless_mode=True)
  finally:
    manager.manager_cleanup()
  # Signal the host only after a normal manager exit and completed cleanup.
  # The compatibility chroot cannot issue its own systemd reboot.
  if params.get_bool('DoReboot'):
    sys.exit(85)


if __name__ == '__main__':
  main()
