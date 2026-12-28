#!/usr/bin/bash
# One-boot bench trial for the existing 20.8 screenless app. Run as comma.
set -euo pipefail
[[ $(id -un) == comma && -f /data/ragepilot-lite && $(< /VERSION) == 20.8 ]]
[[ $(< /data/params/d/IsOnroad) == 0 && $(< /data/params/d/IsOffroad) == 1 && $(< /data/params/d/IsEngaged) == 0 ]]
cd /data/ragepilot-bench
[[ -s .ragepilot-commit && -x /data/ragepilot-port/native/bin/python3 ]]
base=/data/ragepilot-port/native
export PATH="$base/bin:/usr/bin:/bin:/usr/local/bin" LD_LIBRARY_PATH="$base/lib" PYTHONPATH="$PWD"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export HOME=/home/comma AGNOS_VERSION=20.8 RAGEPILOT_HARDWARE=lite DISABLE_DRIVER=1
export RAGEPILOT_SCREENLESS_STATS=1 RAGEPILOT_OBSERVER=0
exec python3 -u -m openpilot.system.manager.screenless
