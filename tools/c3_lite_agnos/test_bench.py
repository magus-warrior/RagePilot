"""Offline tests. Never open a real block device."""
import hashlib
import io
import os
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "agnos_runtime"))
import device
import finalize
from images import expand
from lite_profile import verify


class Bench(unittest.TestCase):
  def setUp(self):
    folder = tempfile.TemporaryDirectory()
    self.addCleanup(folder.cleanup)
    self.root = Path(folder.name)

  def version(self, override=""):
    return subprocess.run(["bash", "-c", 'source "$1"; ragepilot_agnos_version "$2"', "test",
                           ROOT / "system/hardware/tici/agnos_version.sh", self.root],
                          capture_output=True, text=True, env=dict(os.environ, AGNOS_VERSION=override))

  def test_installed_version_and_rollback(self):
    self.assertEqual(self.version().stdout.strip(), "10.1")
    (self.root / "AGNOS").touch()
    self.assertNotEqual(self.version().returncode, 0)
    for v in ("10.1", "15.1", "20.8", "21.0-rc1", "10.1"):
      (self.root / "VERSION").write_text(v)
      self.assertEqual(self.version().stdout.strip(), v)
      self.assertNotEqual(self.version("0.1").returncode, 0)
    for v in ("", "20.8\n10.1", "bad value"):
      (self.root / "VERSION").write_text(v)
      self.assertNotEqual(self.version().returncode, 0)

  def test_finalize_selection(self):
    class AB:
      PRIORITY, ACTIVE, SUCCESS, UNBOOTABLE = 3, 4, 8, 16

    flags = dict(boot_a=9, boot_b=15, xbl_a=1, xbl_b=7)
    finalize.check_flags(AB, 2, flags)
    with self.assertRaises(ValueError):
      finalize.check_flags(AB, 1, flags)
    for key, value in (("boot_b", 7), ("boot_b", 31), ("boot_b", 13), ("boot_b", 11),
                       ("boot_a", 13), ("boot_a", 25), ("xbl_b", 3), ("xbl_a", 5)):
      with self.subTest(key=key, value=value), self.assertRaises(ValueError):
        finalize.check_flags(AB, 2, dict(flags, **{key: value}))

  def test_board(self):
    (self.root / "qcom,board-id").write_bytes(struct.pack(">4I", 8, 0, 32, 0))
    (self.root / "qcom,msm-id").write_bytes(struct.pack(">6I", 0x155, 0x20001, 0x141, 0x20001, 0x141, 0x20000))
    with patch.object(device, "DT", self.root):
      for board in (b"comma tizi", b"comma mici", b"other"):
        (self.root / "model").write_bytes(board)
        with self.assertRaises(ValueError):
          device.check_tree()
      (self.root / "model").write_bytes(b"comma tici\0")
      device.check_tree()
      (self.root / "qcom,board-id").write_bytes(bytes(16))
      with self.assertRaises(ValueError):
        device.check_tree()

  def test_corruption(self):
    file = self.root / "source"
    spec = (4, hashlib.sha256(b"abcd").hexdigest())
    for data in (b"abc", b"abcd0", b"axcd"):
      file.write_bytes(data)
      with self.assertRaises(ValueError):
        verify(file, spec)

  def test_readback_and_padding(self):
    for name in device.TARGET:
      data = os.urandom(4096)
      spec = (len(data), hashlib.sha256(data).hexdigest())
      with tempfile.TemporaryFile(buffering=0) as dst, patch.dict(device.TARGET, {name: spec}):
        dst.write(b"x" * 8192)
        device.write_image(name, dst, io.BytesIO(data))
        dst.seek(0)
        self.assertEqual(dst.read(4096), data)
        if name == "system":
          self.assertEqual(dst.read(64), bytes(64))
        self.assertEqual(dst.read(32), b"x" * 32)

  def test_reject_live_b_or_bootable_backup(self):
    class AB:
      UNBOOTABLE, SUCCESS = 2, 1
      def boot_slot(self):
        return "a"
    for slot, lun, b in [(("b", "20.8"), 2, 2), (("a", "10.1"), 1, 1), (("a", "10.1"), 2, 2)]:
      with patch.object(device, "power"), patch.object(device, "running", return_value=slot), \
           patch.object(device, "state", return_value=(lun, b)), self.assertRaises(ValueError):
        device.preflight(AB())

  def test_sparse(self):
    header = struct.pack("<I4H4I", 0xed26ff3a, 1, 0, 28, 12, 4096, 4, 4, 0)
    data = header + struct.pack("<H2xII", 0xcac1, 1, 4108) + b"a" * 4096
    data += struct.pack("<H2xII", 0xcac2, 1, 16) + b"test"
    data += struct.pack("<H2xII", 0xcac2, 1, 16) + bytes(4)
    data += struct.pack("<H2xII", 0xcac3, 1, 12)
    with tempfile.TemporaryFile() as dst:
      expand(io.BytesIO(data), dst, 16384)
      dst.seek(0)
      self.assertEqual(dst.read(), b"a" * 4096 + b"test" * 1024 + bytes(8192))
      dst.seek(0)
      with self.assertRaises(ValueError):
        expand(io.BytesIO(data + b"x"), dst, 16384)


if __name__ == "__main__":
  unittest.main()
