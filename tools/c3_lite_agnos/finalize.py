#!/usr/bin/env python3
"""Verify the permanent B selection after accept-b. No partition writes or reboot."""
from contextlib import ExitStack
import fcntl
import hashlib
import os
from pathlib import Path
import struct
import types

import device
from lite_profile import ABCTL, require


def check_flags(ab, lun, flags):
  require(lun == 2, "UFS is not set to boot from B")
  a, b = flags["boot_a"], flags["boot_b"]
  require(b & ab.ACTIVE and b & ab.SUCCESS and not b & ab.UNBOOTABLE, "B is not active and successful")
  require((b & ab.PRIORITY) > (a & ab.PRIORITY), "B is not preferred")
  require(flags["xbl_b"] & ab.ACTIVE and not flags["xbl_a"] & ab.ACTIVE, "XBL selection mismatch")
  require(a & ab.SUCCESS and not a & (ab.ACTIVE | ab.UNBOOTABLE), "A recovery flags changed")


def verify_selection(ab):
  require(device.running() == ("b", "20.8") and ab.boot_slot() == "b", "not running 20.8 on B")
  flags = {}
  with ExitStack() as stack:
    for disk in ab.DISKS:
      gpt = ab.GPT(stack, disk)
      require(gpt.sector == 4096 and 1 in gpt.valid_copies and gpt.arrays.get(gpt.last) == gpt.arrays[1],
              f"GPT copies disagree on {disk}")
      for name, offset in gpt.partitions.items():
        if name in ("boot_a", "boot_b", "xbl_a", "xbl_b"):
          require(name not in flags, f"duplicate {name}")
          flags[name] = struct.unpack_from("<Q", gpt.entries, offset + 48)[0]
    check_flags(ab, ab.query_lun(ab.open_ufs_sg(stack)), flags)


def main():
  require(os.geteuid() == 0, "run with sudo to read boot metadata")
  code = Path("/usr/sbin/abctl").read_bytes()
  require(hashlib.sha256(code).hexdigest() == ABCTL, "unexpected slot tool")
  ab = types.ModuleType("abctl20")
  exec(compile(code, "abctl20.py", "exec"), ab.__dict__)
  with open("/run/ragepilot-agnos.lock", "a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    device.hardware()
    device.power()
    if device.SAVE.exists():
      require((device.SAVE / "accepted").is_file(), "accept the B trial before finalizing")
    verify_selection(ab)
    device.verify_b(live=True)
    verify_selection(ab)
    print("AGNOS 20.8 B is active, successful and preferred. A remains available for recovery.")


if __name__ == "__main__":
  main()
