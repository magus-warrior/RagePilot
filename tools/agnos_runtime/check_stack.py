"""Exercise manager preimports and inspect executable dependencies. No process starts."""
import importlib
import os
from pathlib import Path
import shutil
import subprocess

from openpilot.system.manager.process import NativeProcess
from openpilot.system.manager.process_config import managed_processes


def inspect_process(process):
  if not isinstance(process, NativeProcess):
    process.prepare()
    return

  cmd, *args = process.cmdline
  if cmd == "python" and args[:1] == ["-m"]:
    if not shutil.which(cmd):
      raise FileNotFoundError(cmd)
    importlib.import_module(args[1])
    return
  path = Path(process.cwd) / cmd
  if not os.access(path, os.X_OK):
    raise FileNotFoundError(path)
  with path.open("rb") as f:
    if f.read(4) != b"\x7fELF":
      return  # Script wrappers need a separate execution test.
  result = subprocess.run(["ldd", path], text=True, capture_output=True)
  missing = [line.strip() for line in result.stdout.splitlines() if "not found" in line]
  if missing or result.returncode:
    raise RuntimeError(", ".join(missing) or result.stderr.strip() or "ldd failed")


if __name__ == "__main__":
  failed = []
  for process in managed_processes.values():
    if not process.enabled:
      continue
    try:
      inspect_process(process)
      print(process.name, "OK")
    except Exception as e:
      failed.append(process.name)
      print(process.name, type(e).__name__, str(e))
  if failed:
    raise SystemExit("Failed dependency checks: " + ", ".join(failed))
