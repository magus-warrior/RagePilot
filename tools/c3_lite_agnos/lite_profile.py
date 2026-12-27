"""Exact lengths, SHA-256 digests and 4 KiB geometry for the tested TICI revision."""
import hashlib
from pathlib import Path

# Boot and firmware entries from RagePilot's AGNOS 10.1 manifest.
FW = {
  "devcfg": (40336, "be44b73dda5be840b09d5347d536459e31098da3fea97596956c0bdad19bdf27"),
  "aop": (184364, "5d764611a683d6a738cf06a1dcf8a926d0f47b5117ad40d3054167de6dd8bd0f"),
  "abl": (274432, "eeb89a74c968a5a2ffce96f23158b72e03e2814adf72ef59d1200ba8ea5d2f39"),
  "xbl_config": (98124, "19791056558c16f8dae787531b5e30b3b3db2ded9d666688df45ce1b91a72bac"),
  "xbl": (3282672, "bcef195b00a1ab685da601f4072722569773ab161e91c8753ad99ca4217a28f5"),
}
A_BOOT = (16029696, "5674ea6767e7198cf1e7def3de66a57061f001ed76d43dc4b4f84de545c53c6f")
# AGNOS 20.8 from openpilot 8acf04083f23506c550aec6d19a8725c7c90a737.
STOCK = (44075008, "fcf2f84d9eac25c34262f34abea4415c3d6947f4537b3b7d3f2e2b7e47c785c3")
SYSTEM = (2147483648, "51242fd7fc3802fa56777cc442110a13c671015d6bbd5438bcff7d785c74813f")
TICI_BOOT = (17573888, "1988808b56295c4a468869d7da8b06acee39bfe502309a16a926cafd6eefc1fe")
ABCTL = "83355e55a04ec221dba2a2cb9d213ab18b9904ddd148601bf8dcced0852fdce0"
TARGET = {"system": SYSTEM, "boot": TICI_BOOT, **FW}
# A device, B device, A start, B start, sector count per slot.
LAYOUT = {
  "system": ("sda6", "sda7", 8712, 3045144, 3036432),
  "boot": ("sde11", "sde28", 49542, 116054, 16384),
  "devcfg": ("sde14", "sde31", 66182, 132694, 32),
  "aop": ("sde1", "sde18", 6, 66518, 128),
  "abl": ("sde8", "sde25", 40966, 107478, 256),
  "xbl_config": ("sdb2", "sdc2", 902, 902, 89),
  "xbl": ("sdb1", "sdc1", 6, 6, 896),
}


def require(condition, message):
  if not condition:
    raise ValueError(message)


def transfer(src, size, dst=None):
  h = hashlib.sha256()
  while size:
    data = src.read(min(size, 1024 * 1024))
    require(data, "short read")
    if dst is not None:
      require(dst.write(data) == len(data), "short write")
    h.update(data)
    size -= len(data)
  return h.hexdigest()


def verify(path, spec, exact=True):
  size, digest = spec
  with Path(path).open("rb") as f:
    require(transfer(f, size) == digest, f"SHA-256 mismatch for {path}")
    require(not exact or not f.read(1), f"trailing data on {path}")
