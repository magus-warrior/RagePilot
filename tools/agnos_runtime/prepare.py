#!/usr/bin/env python3
"""Build a read-only 10.1 userspace file without flashing the OS."""
import argparse
import hashlib
import lzma
import os
from pathlib import Path
import tempfile

from images import expand, fetch, require, verify

RAW = "1badfe72851628d6cf9200a53a6151bb4e797b49c717141409fc57138eae388a"
SPARSE = "328e90c62068222dfd98f71dd3f6251fcb962f082b49c6be66ab2699f5db6f4f"
SIZE = 10 * 2**30


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument("output", type=Path)
  args = parser.parse_args()
  os.umask(0o077)
  out = args.output.resolve()
  require(not out.exists(), "choose a new file")
  cache = Path.home() / ".cache/ragepilot-agnos"
  cache.mkdir(exist_ok=True, parents=True)
  source = fetch(cache, "runtime.sparse.xz", f"https://commadist.azureedge.net/agnosupdate/system-{RAW}.img.xz")
  with tempfile.TemporaryDirectory(dir=out.parent) as tmp:
    sparse = Path(tmp, "sparse")
    raw = Path(tmp, "raw")
    h = hashlib.sha256()
    with lzma.open(source) as src, sparse.open("xb") as dst:
      for chunk in iter(lambda: src.read(1024 * 1024), b""):
        h.update(chunk)
        dst.write(chunk)
    require(h.hexdigest() == SPARSE, "unexpected 10.1 sparse image")
    with sparse.open("rb") as src, raw.open("xb") as dst:
      expand(src, dst, SIZE)
    verify(raw, (SIZE, RAW))
    raw.rename(out)
  print("Verified userspace image", out)


if __name__ == "__main__":
  main()
