"""Host-side helpers for pinned AGNOS sparse images."""
from pathlib import Path
import hashlib
import struct
import subprocess as sp
import tempfile


def require(condition, message):
  if not condition:
    raise ValueError(message)


def verify(path, spec):
  h = hashlib.sha256()
  with Path(path).open("rb") as f:
    for chunk in iter(lambda: f.read(1024 * 1024), b""):
      h.update(chunk)
  require((Path(path).stat().st_size, h.hexdigest()) == spec, f"image verification failed for {path}")


def fetch(cache, name, url, digest=None):
  path = cache / name
  if not path.exists():
    print("Downloading", name, flush=True)
    with tempfile.NamedTemporaryFile(dir=cache, delete=False) as f:
      tmp = Path(f.name)
    try:
      sp.run(["curl", "-q", "-fsSL", "--proto", "=https", "--retry", "2", "-o", tmp, url], check=True)
      if digest:
        verify(tmp, (tmp.stat().st_size, digest))
      tmp.replace(path)
    finally:
      tmp.unlink(missing_ok=True)
  if digest:
    verify(path, (path.stat().st_size, digest))
  return path


def expand(src, dst, expected):
  magic, major, minor, fh, ch, bs, blocks, count, _ = struct.unpack("<I4H4I", src.read(28))
  require((magic, major, minor, fh, ch, bs, blocks * bs) == (0xed26ff3a, 1, 0, 28, 12, 4096, expected), "sparse header")
  for _ in range(count):
    kind, blocks, total = struct.unpack("<H2xII", src.read(12))
    size = blocks * bs
    require(dst.tell() + size <= expected, "sparse overflow")
    if kind == 0xcac1 and total == 12 + size:
      while size:
        data = src.read(min(size, 1024 * 1024))
        require(data, "short raw chunk")
        dst.write(data)
        size -= len(data)
    elif kind == 0xcac2 and total == 16:
      fill = src.read(4)
      require(len(fill) == 4, "short fill")
      if fill == bytes(4):
        dst.seek(size, 1)
      else:
        for _ in range(blocks):
          dst.write(fill * (bs // 4))
    elif kind == 0xcac3 and total == 12:
      dst.seek(size, 1)
    else:
      raise ValueError("invalid sparse chunk")
  require(dst.tell() == expected and not src.read(1), "sparse length")
  dst.truncate()
