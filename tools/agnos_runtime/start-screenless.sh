#!/usr/bin/bash
# The maintenance launcher calls this only on an accepted release.
set -eo pipefail
cd "$(dirname "$0")"
source ./display.sh
[[ -f /AGNOS && -f /TICI && -f /data/ragepilot-runtime/bench ]]
[[ $(< /data/ragepilot-runtime/bench) == "$(< /VERSION)" ]]
[[ $(< /data/params/d/IsOnroad) == 0 && $(< /data/params/d/IsOffroad) == 1 ]]
if ! ragepilot_screenless; then
  echo 'No confirmed missing display. Keeping the maintenance launcher.'
  exit 0
fi
if sudo -n systemctl is-active --quiet ragepilot-headless.service; then
  exit 0
fi
# Suppress the failing compositor only for this boot.
sudo -n systemctl stop magic.service || true
sudo -n systemd-run --collect --unit=ragepilot-headless --slice=app.slice --property=TimeoutStopSec=10 --property=LimitRTPRIO=53 \
  --property=Restart=on-failure --property=RestartSec=10 --property=StartLimitIntervalSec=90 \
  --property=StartLimitBurst=3 /usr/comma/run_in_app_group.sh /usr/bin/bash "$PWD/runtime.sh" headless
# AGNOS applies a global 128 MiB background drop-in after transient unit properties.
sudo -n systemctl set-property --runtime ragepilot-headless.service MemoryMax=384M
