#!/usr/bin/env python3
"""C3 Lite bench upgrade. Default to a read-only inventory."""
import argparse
from contextlib import ExitStack
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import stat
import struct
import subprocess
import tempfile
import types

from lite_profile import ABCTL, A_BOOT, FW, LAYOUT, TARGET, require, transfer, verify

HERE = Path(__file__).resolve().parent
SAVE = Path("/data/ragepilot-agnos-trial")
LAUNCH = Path("/data/continue.sh")
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
DT = Path("/proc/device-tree")


def check_tree():
  require((DT / "model").read_bytes().rstrip(b"\0") == b"comma tici", "not TICI")
  require((DT / "qcom,board-id").read_bytes() == struct.pack(">4I", 8, 0, 32, 0), "board revision")
  require((DT / "qcom,msm-id").read_bytes() == struct.pack(">6I", 0x155, 0x20001, 0x141, 0x20001, 0x141, 0x20000), "SoC revision")


def hardware():
  require(Path("/data/ragepilot-lite").is_file() and Path("/TICI").is_file(), "requires an existing Lite installation")
  check_tree()
  for name, layout in LAYOUT.items():
    for i, slot in enumerate("ab"):
      dev = Path("/sys/class/block", layout[i])
      path = partition(name, slot)
      require(path.resolve() == Path("/dev", layout[i]) and path.is_block_device(), f"unexpected {path}")
      require(int((dev / "start").read_text()) == layout[2 + i] * 8 and
              int((dev / "size").read_text()) == layout[4] * 8, f"geometry {path}")
  for name, spec in dict(boot=A_BOOT, **FW).items():
    verify(partition(name, "a"), spec, exact=False)


def partition(name, slot):
  return Path("/dev/disk/by-partlabel", f"{name}_{slot}")


def running():
  slot = subprocess.check_output(["abctl", "--boot_slot"], text=True).strip()
  require(slot in ("_a", "_b"), "unknown boot slot")
  require(os.stat("/").st_dev == partition("system", slot[1]).stat().st_rdev, "root device mismatch")
  return slot[1], Path("/VERSION").read_text().strip()


def state(ab, save=None, strict=False):
  flags = {}
  with ExitStack() as stack:
    for disk in ab.DISKS:
      g = ab.GPT(stack, disk)
      require(g.sector == 4096 and 1 in g.valid_copies, "invalid primary GPT")
      if strict:
        require(g.arrays.get(g.last) == g.arrays[1], "GPT copies disagree")
      if save:
        for offset in (0, (g.last - 5) * 4096):
          data = os.pread(g.f.fileno(), 6 * 4096, offset)
          require(len(data) == 6 * 4096, "short GPT read")
          (save / f"{Path(disk).name}-{offset}.gpt").write_bytes(data)
      for name, offset in g.partitions.items():
        flags[name] = struct.unpack_from("<Q", g.entries, offset + 48)[0]
    lun = ab.query_lun(ab.open_ufs_sg(stack))
  require(flags["boot_a"] & ab.SUCCESS and not flags["boot_a"] & ab.UNBOOTABLE, "A is not successful")
  return lun, flags["boot_b"]


def power():
  for name, value in (("IsOffroad", b"1"), ("IsOnroad", b"0"), ("SshEnabled", b"1")):
    require(Path("/data/params/d", name).read_bytes() == value, name)
  require(Path("/data/params/d/GithubSshKeys").stat().st_size > 0, "missing SSH keys")
  require(not Path("/data/__system_reset__").exists(), "reset requested")
  require(int(Path("/sys/class/hwmon/hwmon1/in1_input").read_text()) >= 4700, "unstable power")
  subprocess.run(["systemctl", "is-active", "--quiet", "ssh"], check=True)


def preflight(ab):
  power()
  require(running() == ("a", "10.1") and ab.boot_slot() == "a", "requires running 10.1 on A")
  lun, b = state(ab)
  require(lun == 1 and b & ab.UNBOOTABLE and not b & ab.SUCCESS, "B must already be unused and unbootable")
  for name in TARGET:
    require(not any(Path("/sys/class/block", LAYOUT[name][1], "holders").iterdir()), f"{name}_b busy")
  require(LAUNCH.is_file() and not LAUNCH.is_symlink() and os.access(LAUNCH, os.X_OK), "unsupported launcher")
  require(b"ragepilot-agnos-trial" not in LAUNCH.read_bytes(), "trial already installed")


def source(name):
  return partition(name, "a") if name in FW else HERE / (name + ".img")


def extent(name):
  return TARGET[name][0] + (64 if name == "system" else 0)


def backup(ab):
  require(shutil.disk_usage("/data").free >= sum(map(extent, TARGET)) + 512 * 2**20, "low space")
  SAVE.mkdir(mode=0o755)
  SAVE.chmod(0o755)
  private = SAVE / "backup"
  private.mkdir(mode=0o700)
  state(ab, private)
  shutil.copyfile(LAUNCH, SAVE / "continue-A")
  os.chmod(SAVE / "continue-A", 0o755)
  (private / "boot-id").write_bytes(BOOT_ID.read_bytes())
  for name in TARGET:
    with partition(name, "b").open("rb") as src, (private / name).open("xb") as dst:
      digest = transfer(src, extent(name), dst)
    verify(private / name, (extent(name), digest))
  files = [*private.iterdir(), SAVE / "continue-A"]
  with (SAVE / "SHA256SUMS").open("x") as out:
    for file in sorted(files):
      with file.open("rb") as f:
        print(transfer(f, file.stat().st_size), " " + str(file.relative_to(SAVE)), file=out)
  os.sync()


def verify_b(live=False):
  for name, spec in TARGET.items():
    if name == "system" and live:
      # The running kernel enabled JBD2 features at bytes 43 and 80 of
      # journal block 262144. Pin the entire observed post-mount image.
      with partition(name, "b").open("rb") as src:
        digest = transfer(src, spec[0])
      require(digest in (spec[1], "0d68e836c12acf0d72e1c759cca0d39994a41cd6b6559e6958635d6b1ea2192c"),
              "unknown mounted system_b contents")
    else:
      verify(partition(name, "b"), spec, exact=False)
    print(name + "_b verified", flush=True)


def write_image(name, dst, src):
  size, expected = TARGET[name]
  if name == "system":
    dst.seek(size)
    require(dst.write(bytes(64)) == 64, "system marker")
  dst.seek(0)
  require(transfer(src, size, dst) == expected, f"{name} changed")
  os.fsync(dst.fileno())
  os.posix_fadvise(dst.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)
  dst.seek(0)
  require(transfer(dst, size) == expected, f"{name} readback")
  if name == "system":
    require(dst.read(64) == bytes(64), "unexpected system marker")


def stage(ab):
  for name, spec in TARGET.items():
    verify(source(name), spec, exact=name not in FW)
  require(not SAVE.exists(), f"existing backup at {SAVE}, refusing to overwrite")
  with ExitStack() as stack:
    # Exclusively claim every inactive target before changing any of them.
    targets = {n: stack.enter_context(os.fdopen(os.open(partition(n, "b"), os.O_RDWR | os.O_EXCL),
                                               "r+b", buffering=0)) for n in TARGET}
    backup(ab)
    preflight(ab)
    for name, dst in targets.items():
      power()
      with source(name).open("rb") as src:
        write_image(name, dst, src)
      print(name + "_b readback OK", flush=True)
  preflight(ab)
  (SAVE / "staged").touch()
  os.sync()
  print("A remains selected. Copy the backup off-device before selection.")


def select(ab):
  require((SAVE / "staged").is_file() and (SAVE / "backup/boot-id").read_bytes() == BOOT_ID.read_bytes(), "stage this boot")
  subprocess.run(["sha256sum", "--quiet", "-c", "SHA256SUMS"], cwd=SAVE, check=True)
  require((SAVE / "continue-A").read_bytes() == LAUNCH.read_bytes(), "launcher changed")
  verify_b()
  preflight(ab)
  with tempfile.NamedTemporaryFile(dir="/data", delete=False) as f:
    f.write((HERE / "maintenance.sh").read_bytes())
    os.fchmod(f.fileno(), 0o755)
  Path(f.name).replace(LAUNCH)
  os.sync()
  ab.change_slot("set_active", "b")
  lun, b = state(ab, strict=True)
  require(lun == 2 and b & ab.RETRIES and not b & (ab.UNBOOTABLE | ab.SUCCESS), "selection failed, do not reboot")
  print("B selected. A remains successful. Reboot manually with stable power and serial recovery available.")


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("command", nargs="?", default="check", choices=["check", "verify-b", "stage-b", "select-b", "accept-b"])
  parser.add_argument("--bench-only", action="store_true")
  args = parser.parse_args()
  hardware()
  print("TICI Lite profile matched. Slot and version", *running())
  if args.command == "check":
    return
  if args.command == "verify-b":
    verify_b(live=running() == ("b", "20.8"))
    return
  require(args.bench_only and os.geteuid() == 0, "requires root and --bench-only")
  os.umask(0o077)
  code = (HERE / "abctl20.py").read_bytes()
  require(hashlib.sha256(code).hexdigest() == ABCTL, "unexpected slot tool")
  ab = types.ModuleType("abctl20")
  exec(compile(code, "abctl20.py", "exec"), ab.__dict__)
  with open("/run/ragepilot-agnos.lock", "a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if args.command == "accept-b":
      require(running() == ("b", "20.8") and (SAVE / "staged").is_file(), "no running B trial")
      require(LAUNCH.read_bytes() == (HERE / "maintenance.sh").read_bytes(), "launcher mismatch")
      power()
      verify_b(live=True)
      require(state(ab)[0] == 2, "boot LUN mismatch")
      ab.change_slot("set_success", "b")
      lun, b = state(ab)
      require(lun == 2 and b & ab.SUCCESS and not b & ab.UNBOOTABLE, "B acceptance failed")
      (SAVE / "accepted").touch()
      os.sync()
      print("B accepted. Maintenance launcher retained.")
      return
    preflight(ab)
    if args.command == "stage-b":
      stage(ab)
    else:
      select(ab)


if __name__ == "__main__":
  main()
