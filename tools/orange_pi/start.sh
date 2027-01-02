#!/usr/bin/env bash
# Run independently of the driving processes. All accessory units are transient.
set -euo pipefail
cd "$(dirname "$0")"
keys=/data/ragepilot-vision
base=/data/ragepilot-port/native
start_unit() {
  local name=$1
  shift
  local restart=on-failure
  if [[ $name == ragepilot-vision-usb ]]; then restart=no; fi
  if ! sudo -n systemctl is-active --quiet "$name.service"; then
    sudo -n systemd-run --collect --no-block --unit="$name" --property=Restart="$restart" \
      --property=RestartSec=10 --property=StartLimitBurst=4 --property=StartLimitIntervalSec=90 "$@"
  fi
}
if [[ ${1:-} == network ]]; then
  start_unit ragepilot-vision-usb /usr/bin/bash "$PWD/usb-network.sh"
  exit
fi
[[ -s $keys/local.pem && -s $keys/local.key && -s $keys/peer.pem ]]
[[ -x $base/bin/python3 ]]
start_shadow() {
  start_unit ragepilot-vision-shadow --uid=comma --gid=comma --nice=15 \
    --property=NoNewPrivileges=yes --property=UMask=0077 --property=DevicePolicy=closed \
    --property=ProtectSystem=strict --property="ReadWritePaths=$keys /dev/shm" \
    --property="InaccessiblePaths=-/data/params -/data/media/0/realdata -$keys/local.key" \
    --property=RestrictAddressFamilies=AF_UNIX \
    --setenv="LD_LIBRARY_PATH=$base/lib" --setenv="PYTHONPATH=$(realpath ../..)" \
    --setenv=PYTHONNOUSERSITE=1 --setenv=OPENBLAS_NUM_THREADS=1 \
    "$base/bin/python3" -B -u -m openpilot.tools.orange_pi.shadow.worker
}
if [[ ${1:-} == shadow ]]; then
  [[ -f $keys/apex && -f $keys/enabled ]] || exit 0
  start_shadow
  exit
fi
start_apex() {
  start_unit ragepilot-vision-send --uid=comma --gid=comma --nice=10 --property=NoNewPrivileges=yes \
    --setenv="LD_LIBRARY_PATH=$base/lib" --setenv="PYTHONPATH=$(realpath ../..)" \
    --setenv=PYTHONNOUSERSITE=1 --setenv=OPENBLAS_NUM_THREADS=1 \
    "$base/bin/python3" -B -u "$PWD/apex_sender.py"
  start_shadow || echo "Pi shadow review unavailable" >&2
}
if [[ ${1:-} == boot ]]; then
  [[ -f $keys/enabled ]] || exit 0
  # LAN discovery works even if a service cable is never attached.
  if [[ -f $keys/apex ]]; then start_apex; fi
  # This runs in a separate unit after screenless startup. Never block the manager.
  while [[ $(cat /sys/class/dual_role_usb/otg_default/data_role) != device ]]; do
    [[ -f $keys/enabled ]] || exit 0
    sleep 2
  done
  start_unit ragepilot-vision-usb /usr/bin/bash "$PWD/usb-network.sh"
  if [[ -f $keys/apex ]]; then exit 0; fi
  for attempt in {1..30}; do
    if ip route get 10.77.5.2 | grep -q 'dev usb0 .*src 10.77.5.1'; then break; fi
    sleep 1
  done
else
  [[ ${1:-} == sender ]]
  if [[ -f $keys/apex ]]; then start_apex; exit 0; fi
fi
ip route get 10.77.5.2 | grep -q 'dev usb0 .*src 10.77.5.1'
start_unit ragepilot-vision-send --uid=comma --gid=comma --nice=10 --property=NoNewPrivileges=yes \
  --setenv="LD_LIBRARY_PATH=$base/lib" --setenv="PYTHONPATH=$(realpath ../..)" \
  --setenv=PYTHONNOUSERSITE=1 --setenv=OPENBLAS_NUM_THREADS=1 \
  "$base/bin/python3" -B -u "$PWD/bridge.py" --keys "$keys" --usb 10.77.5.2 --usb-source 10.77.5.1 --quiet
