import errno
import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

from openpilot.system.hardware.tici import hardware as hw
from openpilot.system.hardware.tici import amplifier


class TestModem(unittest.TestCase):
  def setUp(self):
    tmp = tempfile.TemporaryDirectory()
    self.addCleanup(tmp.cleanup)
    self.path = Path(tmp.name) / 'modem'
    target = patch.object(hw, 'MODEM_STATE', self.path)
    target.start()
    self.addCleanup(target.stop)
    self.device = hw.Tici()
    self.device.host_modem = True
    self.device.get_modem = Mock(side_effect=AssertionError("Unexpected legacy modem call"))
    self.device.nm = Mock()
    self.device.nm.Get.side_effect = RuntimeError("no NetworkManager")

  def tearDown(self):
    if self.device.host_modem:
      self.device.get_modem.assert_not_called()

  def test_initializing(self):
    for state in (None, '{', '[]', '{"state":"INITIALIZING","connected":false}', '{"connected":true,"seconds_since_boot":-60}'):
      if state is not None:
        self.path.write_text(state)
      self.assertEqual(self.device.get_network_type(), hw.NetworkType.none)
      self.assertIsNone(self.device.get_network_info())
      self.assertEqual(self.device.get_modem_temperatures(), [])
      self.assertEqual(self.device.get_sim_info()['sim_state'], ['ABSENT'])
      self.assertEqual(self.device.get_modem_data_usage(), (-1, -1))
      self.device.configure_modem()

  def test_connected(self):
    state = dict(seconds_since_boot=time.monotonic(), connected=True, state="CONNECTED", temperatures=[37, 255],
                 network_type="lte", signal_quality=80, channel=70000, tx_bytes=123, rx_bytes=456, iccid="test")
    self.path.write_text(json.dumps(state))
    self.assertEqual(self.device.get_network_type(), hw.NetworkType.cell4G)
    self.assertEqual(self.device.get_modem_temperatures(), [37])
    self.assertEqual(self.device.get_modem_data_usage(), (123,456))
    self.assertEqual(self.device.get_network_strength(hw.NetworkType.cell4G), hw.NetworkStrength.great)
    self.assertEqual(self.device.get_sim_info()['sim_state'], ['READY'])
    self.assertEqual(self.device.get_network_info()['channel'], 0)
    self.device.nm.Get.side_effect = None
    self.device.bus = Mock()
    self.device.bus.get_object.return_value.Get.return_value = '802-11-wireless'
    self.assertEqual(self.device.get_network_type(), hw.NetworkType.wifi)

  def test_missing_drive(self):
    with patch.object(Path, "exists", return_value=False), patch.object(hw.subprocess, "check_output") as command:
      self.assertEqual(self.device.get_nvme_temperatures(), [])
      command.assert_not_called()

  def test_amp_retry(self):
    for profile, attempts in (("lite", 2), ("standard", 15)):
      amp = amplifier.Amplifier()
      amp._set_configs = Mock(side_effect=OSError(errno.ENOTCONN, "disconnected"))
      with patch.dict(os.environ, RAGEPILOT_HARDWARE=profile), patch.object(time, "sleep"), patch("builtins.print"):
        self.assertFalse(amp.set_configs([]))
        self.assertEqual(amp._set_configs.call_count, attempts)

  def test_legacy(self):
    self.device.host_modem = False
    self.device.get_modem.side_effect = None
    self.device.get_modem.return_value.Get.return_value = '/'
    self.assertEqual(self.device.get_sim_info()['sim_state'], ['ABSENT'])
    self.device.get_modem.assert_called_once()


if __name__ == '__main__':
  unittest.main()
