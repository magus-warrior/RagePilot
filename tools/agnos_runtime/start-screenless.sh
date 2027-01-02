#!/usr/bin/bash
# The maintenance launcher calls this only on an accepted release.
set -eo pipefail
cd "$(dirname "$0")"
source ./display.sh
[[ -f /AGNOS && -f /TICI && -f /data/ragepilot-runtime/bench ]]
[[ $(< /data/ragepilot-runtime/bench) == "$(< /VERSION)" ]]
mode=headless
memory=384M
if [[ -f /data/ragepilot-lite && -s ../../.ragepilot-commit && $(< /VERSION) == 20.8 && $(sudo -n abctl --boot_slot) == _b ]]; then
  mode=observe
  memory=2304M
else
  [[ $(< /data/params/d/IsOnroad) == 0 && $(< /data/params/d/IsOffroad) == 1 ]]
fi
if ! ragepilot_screenless; then
  echo 'No confirmed missing display. Keeping the maintenance launcher.'
  exit 0
fi
if sudo -n systemctl is-active --quiet ragepilot-headless.service; then
  exit 0
fi
# Suppress the failing compositor only for this boot.
sudo -n systemctl stop magic.service || true
sudo -n systemd-run --collect --unit=ragepilot-headless --slice=app.slice --property=TimeoutStopSec=10 --property=LimitRTPRIO=99 \
  --property=Restart=on-failure --property=RestartSec=10 --property=StartLimitIntervalSec=90 \
  --property=StartLimitBurst=3 /usr/comma/run_in_app_group.sh /usr/bin/bash "$PWD/runtime.sh" "$mode"
# AGNOS applies a global 128 MiB background drop-in after transient unit properties.
sudo -n systemctl set-property --runtime ragepilot-headless.service MemoryMax="$memory"

# Opt-in paired vision receiver. The separate unit waits for a service cable.
if [[ $mode == observe && -f /data/ragepilot-vision/enabled ]]; then
  sudo -n systemd-run --no-block --collect --unit=ragepilot-vision-wait --uid=comma \
    /usr/bin/bash "$PWD/../orange_pi/start.sh" boot || echo "Could not launch USB vision. Screenless startup continues."
fi
