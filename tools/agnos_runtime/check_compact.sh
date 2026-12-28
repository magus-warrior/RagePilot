#!/usr/bin/bash
# Offroad checks only. Never start a second manager or use the live message bus.
set -euo pipefail
cd "$(dirname "$0")/../.."
[[ -f /TICI && $(< /VERSION) == 20.8 && $(< /data/params/d/IsOnroad) == 0 ]]
case ${1:-local} in
  local) app=$PWD ;;
  bench) app=/data/ragepilot-bench ;;
  *) exit 2 ;;
esac
if (( EUID != 0 )); then
  exec sudo -n unshare --mount --propagation private bash tools/agnos_runtime/check_compact.sh "$@"
fi
[[ $(readlink /proc/self/ns/mnt) != "$(readlink /proc/1/ns/mnt)" ]]
for dir in /dev/shm /data/params /data/ragepilot-runtime; do
  mount -t tmpfs -o nosuid,nodev,mode=1777,size=64m tmpfs "$dir"
done
export RAGEPILOT_HARDWARE=standard
unset DISABLE_DRIVER
if [[ -f /data/ragepilot-lite ]]; then
  export RAGEPILOT_HARDWARE=lite DISABLE_DRIVER=1
fi
exec runuser -u comma -- bash -euc '
  scripts=$1
  cd "$2"
  base=/data/ragepilot-port/native
  [[ -x $base/bin/python3 && ! -e /data/ragepilot-runtime/10.1.img ]]
  export PATH="$base/bin:/usr/bin:/bin:/usr/local/bin" LD_LIBRARY_PATH="$base/lib" PYTHONPATH="$PWD"
  export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 AGNOS_VERSION=20.8
  bash "$scripts/probe.sh"
  python3 "$scripts/check_stack.py"
  python3 "$scripts/check_compact.py"
' check "$PWD/tools/agnos_runtime" "$app"
