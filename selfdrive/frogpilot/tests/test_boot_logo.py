import shutil
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from PIL import Image

from openpilot.selfdrive.frogpilot import frogpilot_functions as fp

ROOT = Path(fp.__file__).parent
IMAGES = ROOT / "assets/other_images"
PORTRAIT = IMAGES / "abrasax_boot_logo.png"
LANDSCAPE = ROOT / "fleetmanager/static/ragepilot-boot.png"


class TestBootLogo(unittest.TestCase):
  def test_same_artwork_on_both_compositors(self):
    with Image.open(PORTRAIT) as portrait, Image.open(LANDSCAPE) as landscape:
      self.assertEqual(landscape.size, (2160, 1080))
      self.assertEqual(landscape.mode, "RGB")
      self.assertLess(max(landscape.getpixel((0, 0))), 32)
      self.assertTrue(np.array_equal(np.asarray(portrait), np.rot90(np.asarray(landscape), -1)))

  def test_install_and_restore(self):
    for name, splash in (("bg.jpg", PORTRAIT), ("bg.png", LANDSCAPE)):
      with self.subTest(name=name), tempfile.TemporaryDirectory() as tmp, patch.object(fp, "run_cmd") as command, \
           patch.object(fp.subprocess, "run") as findmnt:
        findmnt.return_value.stdout = "ro,relatime\n"
        target = Path(tmp) / name
        stock = IMAGES / ("stock_" + name)
        shutil.copyfile(stock, target)

        fp._set_boot_logo(target.parent)
        self.assertEqual(command.call_args_list[1].args[0], ["sudo", "cp", splash, target])
        self.assertEqual(command.call_args.args[0], ["sudo", "mount", "-o", "remount,ro,relatime", "/"])

        shutil.copyfile(splash, target)
        command.reset_mock()
        fp._set_boot_logo(target.parent)
        command.assert_not_called()
        fp._set_boot_logo(target.parent, restore=True)
        self.assertEqual(command.call_args_list[1].args[0], ["sudo", "cp", stock, target])

  def test_missing_background_does_not_remount(self):
    with tempfile.TemporaryDirectory() as tmp, patch.object(fp, "run_cmd") as command:
      fp._set_boot_logo(Path(tmp))
      command.assert_not_called()
