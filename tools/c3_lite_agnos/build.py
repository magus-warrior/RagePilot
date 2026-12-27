#!/usr/bin/env python3
"""Build pinned bench images on a Linux host. No device access."""
import argparse
import hashlib
import lzma
import os
from pathlib import Path, PurePosixPath
import shutil
import struct
import subprocess as sp
import sys
import tarfile
import tempfile
import zlib

from lite_profile import ABCTL, STOCK, SYSTEM, TICI_BOOT, require, verify

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "agnos_runtime"))
from images import expand, fetch

BUILDER = "65b6cbf5e2"
KERNEL = "17cbf506c481e84827f309d5f55f7df71a0694f7"
OLD = "8b4b117689be967a5ff48c77ec3c3112ff8ce0e9"
SPARSE = "a78a1e21136f1aa8ccb8ae927e981bbb27aaa5e647548f6964493e76e8ef8e61"
DTS = "arch/arm64/boot/dts"
BASE = "https://commadist.azureedge.net/agnosupdate"


def unpack(archive, prefix, allowed):
  # Extract only regular source files into the private build directory.
  with tarfile.open(archive) as tar:
    for item in tar:
      path = PurePosixPath(item.name)
      if not item.isfile() or path.is_absolute() or ".." in path.parts:
        continue
      name = str(PurePosixPath(*path.parts[1:]))
      if not any(name == p or name.startswith(p + "/") for p in allowed):
        continue
      dest = Path(prefix, name)
      dest.parent.mkdir(exist_ok=True, parents=True)
      with tar.extractfile(item) as src, dest.open("xb") as dst:
        shutil.copyfileobj(src, dst)


def pack(stock, payload):
  Path("payload").write_bytes(payload)
  cmdline = stock[64:576].split(b"\0")[0].decode()
  sp.run([sys.executable, "-I", "builder/tools/mkbootimg", "--kernel", "payload", "--ramdisk", "/dev/null",
          "--cmdline", cmdline, "--pagesize", "4096", "--base", "0x80000000", "--kernel_offset", "0x8000",
          "--ramdisk_offset", "0x8000", "--tags_offset", "0x100", "--output", "unsigned"], check=True)
  sig = sp.check_output(["openssl", "dgst", "-sha256", "-sign", "builder/vble-qti.key", "unsigned"])
  return Path("unsigned").read_bytes() + sig.ljust(2048, b"\0")


def boot(cache):
  unpack(fetch(cache, "agnos-builder.tar.gz", f"https://codeload.github.com/commaai/agnos-builder/tar.gz/{BUILDER}",
               "affea0afbe930deef7fb0df9c7eff183c8e30125b4b3fce15c4f3983144fa0fa"),
         "builder", ["tools/mkbootimg", "vble-qti.key", "userspace/root/usr/sbin/abctl"])
  unpack(fetch(cache, "agnos-kernel-sdm845.tar.gz", f"https://codeload.github.com/commaai/agnos-kernel-sdm845/tar.gz/{KERNEL}",
               "9dfbf6262c2e32885bb235ceb7ddea94188b4eb20ca70164e4bd92f121c64410"),
         "kernel", ["include", DTS])
  tree = Path("kernel", DTS, "qcom")
  shutil.copyfile(fetch(cache, "comma_tici.dts", f"https://raw.githubusercontent.com/commaai/agnos-kernel-sdm845/{OLD}/{DTS}/qcom/comma_tici.dts",
                        "fb006ce21bf3e39735348660108a28eb95967acb2af8352c059c771238305dd8"), tree / "comma_tici.dts")
  for model in ("tici", "tizi"):
    source = sp.check_output(["cpp", "-nostdinc", "-I", "kernel/include", "-I", f"kernel/{DTS}", "-I", tree,
                              "-undef", "-D__DTS__", "-x", "assembler-with-cpp", tree / f"comma_{model}.dts"])
    sp.run(["dtc", "-H", "both", "-q", "-q", "-I", "dts", "-O", "dtb", "-o", f"{model}.dtb"], input=source, check=True)
  with lzma.open(fetch(cache, "boot.img.xz", f"{BASE}/boot-{STOCK[1]}.img.xz")) as f:
    stock = f.read(STOCK[0] + 1)
  require(len(stock) == STOCK[0] and hashlib.sha256(stock).hexdigest() == STOCK[1], "stock boot")
  payload = stock[4096:4096 + struct.unpack_from("<I", stock, 8)[0]]
  require(pack(stock, payload) == stock, "stock image did not reproduce")
  require(payload.startswith(b"UNCOMPRESSED_IMG"), "kernel format")
  split = 20 + struct.unpack_from("<I", payload, 16)[0]
  kernel, trees = payload[20:split], payload[split:]
  require(Path("tizi.dtb").read_bytes() in trees, "control DTB mismatch")
  trees += Path("tici.dtb").read_bytes()
  compressed = sp.check_output(["gzip", "-n", "-9", "-c"], input=kernel)
  image = pack(stock, compressed + trees)
  z = zlib.decompressobj(31)
  require(z.decompress(image[4096:4096 + len(compressed + trees)]) == kernel and z.eof and z.unused_data == trees,
          "packed kernel or device trees changed")
  Path("boot.img").write_bytes(image)
  verify("boot.img", TICI_BOOT)
  shutil.copyfile("builder/userspace/root/usr/sbin/abctl", "abctl20.py")
  verify("abctl20.py", (Path("abctl20.py").stat().st_size, ABCTL))


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("output", type=Path, help="new directory outside the repository")
  parser.add_argument("--cache", type=Path, default=Path.home() / ".cache/ragepilot-agnos")
  parser.add_argument("--with-system", action="store_true", help="also expand the verified 2 GiB system image")
  args = parser.parse_args()
  root = Path(__file__).resolve().parent
  cache, out = args.cache.resolve(), args.output.resolve()
  require(not out.exists() and root not in out.parents, "use a new output directory outside the tool")
  os.umask(0o077)
  cache.mkdir(parents=True, exist_ok=True)
  with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
    os.chdir(tmp)
    boot(cache)
    files = ["boot.img", "abctl20.py"]
    if args.with_system:
      src = fetch(cache, "system.sparse", f"{BASE}/system-{SYSTEM[1]}.img", SPARSE)
      with src.open("rb") as f, open("system.img", "xb") as dst:
        expand(f, dst, SYSTEM[0])
      verify("system.img", SYSTEM)
      files.append("system.img")
    bundle = Path("bundle")
    bundle.mkdir()
    for file in files:
      Path(file).rename(bundle / file)
    for file in ("device.py", "lite_profile.py", "maintenance.sh", "finalize.py"):
      shutil.copyfile(root / file, bundle / file)
    bundle.rename(out)
    os.chdir(out.parent)
  print("Verified", out, "boot SHA-256", TICI_BOOT[1])


if __name__ == "__main__":
  main()
