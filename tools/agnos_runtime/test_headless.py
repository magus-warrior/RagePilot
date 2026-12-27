"""Screenless startup tests with fake sysfs, params and HTTP inputs."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from system.manager.headless import allowed, offroad, verified_offroad


class Params(dict):
  def get_bool(self, key):
    return self.get(key) == b"1"


class Screenless(unittest.TestCase):
  def test_display(self):
    with tempfile.TemporaryDirectory() as tmp:
      def detect():
        return subprocess.check_output(["bash", "-ec", 'source "$1"; ragepilot_display "$2"',
                                        "test", HERE / "display.sh", tmp], text=True).strip()

      root = Path(tmp)
      self.assertEqual(detect(), "unknown")
      (root / "TICI").touch()
      dev = root / "sys/devices/platform/soc/894000.i2c/i2c-2/2-0017"
      dev.mkdir(parents=True)
      (dev / "name").write_text("another chip")
      self.assertEqual(detect(), "unknown")
      (dev / "name").write_text("samsung_i2c_touchpa\n")
      (dev.parent / "2-0038/driver").mkdir(parents=True)  # unrelated light sensor
      self.assertEqual(detect(), "missing")
      (dev / "driver").mkdir()
      self.assertEqual(detect(), "unknown")
      (dev / "input/input7/event7").mkdir(parents=True)
      self.assertEqual(detect(), "present")
      (root / "TICI").unlink()
      self.assertEqual(detect(), "unknown")

  def test_road_state(self):
    params, shared = Params(IsOnroad=b"0", IsOffroad=b"1"), Params()
    self.assertTrue(offroad(params, shared))
    self.assertFalse(offroad(params, Params(IsOnroad=b"1")))
    for key, value in (("IsOnroad", b"1"), ("IsOffroad", b"0"), ("IsEngaged", b"1"), ("IsOnroad", None)):
      self.assertFalse(offroad(Params(params, **{key: value}), shared))

  def test_ignition_and_stale_messages_lock_writes(self):
    state = dict(manager=True, ignition=False, started=False, checked=50)
    self.assertTrue(verified_offroad(state, 50.2))
    for field in ('manager', 'ignition', 'started'):
      self.assertFalse(verified_offroad(dict(state, **{field: None}), 50.2))
      self.assertFalse(verified_offroad(dict(state, **{field: not state[field]}), 50.2))
    self.assertFalse(verified_offroad(state, 51))
    self.assertFalse(verified_offroad(state, 49))

  def test_manager_edge(self):
    from types import SimpleNamespace as NS
    from system.manager.screenless import ready, PROCESSES
    class Messages(dict):
      alive = dict(deviceState=True, pandaStates=True)
      valid = dict(deviceState=True, pandaStates=True)
    panda = NS(ignitionLine=False, ignitionCan=False)
    sm = Messages(deviceState=NS(started=False), pandaStates=[panda])
    self.assertFalse(ready(sm))
    panda.ignitionCan = True
    self.assertFalse(ready(sm))  # waiting for normal hardwared gates
    sm['deviceState'].started = True
    self.assertTrue(ready(sm))
    for checks in (sm.valid, sm.alive):
      for name in checks:
        checks[name] = False
        self.assertFalse(ready(sm))
        checks[name] = True
    panda.ignitionCan = False
    self.assertFalse(ready(sm))
    panda.ignitionLine = True
    self.assertTrue(ready(sm))
    sm['pandaStates'] = []
    self.assertFalse(ready(sm))
    self.assertTrue({'pandad','hardwared','card','controlsd','camerad','toad_modeld','cockpit'} <= PROCESSES)
    self.assertFalse({'ui','fleet_manager','updated','uploader'} & PROCESSES)

  def test_routes(self):
    local = "http://127.0.0.1:8082"
    for path in ("/ragepilot/controls", "/ragepilot/models", "/tools", "/road/live"):
      self.assertTrue(allowed("POST", path, local, local))
      for origin in (None, "null", "https://other.example"):
        self.assertFalse(allowed("POST", path, origin, local))
    for path in ("/lock_doors", "/unlock_doors", "/reboot_device", "/ragepilot/model-reboot", "/road/standby"):
      self.assertFalse(allowed("POST", path, local, local))
    self.assertFalse(allowed("GET", "/road/live", None, local))
    self.assertTrue(allowed("GET", "/ragepilot/health", None, local))
    self.assertFalse(allowed("DELETE", "/ragepilot/controls", local, local))


if __name__ == "__main__":
  unittest.main()
