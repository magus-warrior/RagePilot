#!/usr/bin/bash
# Launched by the accepted 20.8 screenless boot path, with the existing user and hardware profile.
set -euo pipefail
[[ $(id -un) == comma && -f /data/ragepilot-lite && $(< /VERSION) == 20.8 ]]
[[ -s .ragepilot-commit && -f system/manager/screenless.py ]]
base=/data/ragepilot-port/native
export PATH="$base/bin:/usr/bin:/bin:/usr/local/bin" LD_LIBRARY_PATH="$base/lib" PYTHONPATH="$PWD"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export HOME=/home/comma AGNOS_VERSION=20.8 RAGEPILOT_HARDWARE=lite DISABLE_DRIVER=1
export RAGEPILOT_SCREENLESS_STATS=1 RAGEPILOT_OBSERVER=0
exec "$base/bin/python3" -u -m openpilot.system.manager.screenless
