#!/usr/bin/env bash
# Run from post_upgrade.sh in its own systemd unit. No changes to OS slots.
set -euo pipefail
stage=$1
commit=$2
state=$3
[[ $stage =~ ^/data/ragepilot-post\.[a-zA-Z0-9]{8}$ && $commit =~ ^[0-9a-f]{40}$ ]]
[[ $state == existing || $state == install || $state == reuse ]]
app=/data/ragepilot-bench
unit=ragepilot-headless.service
sudo -n systemctl set-property --runtime ragepilot-install.service MemoryMax=640M
cd "$stage/app"
[[ ! -L "$app" && ! -L "$stage/app" && -s /data/ragepilot-runtime/bench ]]
[[ $(< /data/params/d/IsOffroad) == 1 && $(< /data/params/d/IsOnroad) == 0 && $(< /data/params/d/IsEngaged) != 1 ]]
if [[ $state == existing ]]; then
  [[ -d $app && -f $app/tools/agnos_runtime/start-screenless.sh ]]
else
  [[ ! -e $app ]]
fi
echo "$commit" > .ragepilot-commit
for check in check-headless check-stack check-compat check-observe; do
  sudo -n bash tools/agnos_runtime/runtime.sh "$check"
done
source tools/agnos_runtime/display.sh
ragepilot_screenless || { echo 'Missing display not confirmed. Keeping the current launcher.' >&2; exit 1; }
if pgrep -x 'camerad|encoderd' >/dev/null; then
  echo 'Close the camera preview before installation.' >&2
  exit 1
fi
# Switch the two directories in one operation, including across a power loss.
exchange() {
  python3 - "$stage/app" "$app" <<'PY'
import ctypes, os, sys
libc = ctypes.CDLL(None, use_errno=True)
if libc.renameat2(-100, os.fsencode(sys.argv[1]), -100, os.fsencode(sys.argv[2]), 2):
  raise OSError(ctypes.get_errno(), "renameat2 exchange")
PY
}
changed=no
was_running=no
rollback() {
  trap - EXIT
  if [[ $changed == yes ]]; then
    sudo -n systemctl stop "$unit" || true
    if [[ $state == existing ]]; then exchange; else mv -T "$app" "$stage/app"; fi
  fi
  if [[ $was_running == yes ]]; then bash "$app/tools/agnos_runtime/start-screenless.sh"; fi
}
sync
cd /data
trap rollback EXIT
if systemctl is-active --quiet "$unit"; then
  was_running=yes
  sudo -n systemctl stop "$unit"
fi
if [[ $state == existing ]]; then exchange; else mv -T "$stage/app" "$app"; fi
changed=yes
bash "$app/tools/agnos_runtime/start-screenless.sh"
for i in {1..35}; do
  if systemctl is-active --quiet "$unit" && curl -fs --max-time 2 http://127.0.0.1:8082/ragepilot/health |
      python3 -c 'import json,sys; d=json.load(sys.stdin); sys.exit(not (d.get("fresh") and d.get("observer") and d.get("manager") and not d.get("stopped") and d.get("ignition") is False and d.get("started") is False and d.get("onroad") is False))' 2>/dev/null; then
    trap - EXIT
    echo "Screenless manager and Panda verified for $commit"
    if [[ $state == existing ]]; then echo "Previous app retained in $stage/app"; fi
    exit 0
  fi
  sleep 1
done
echo 'Startup failed. Restoring previous app.' >&2
exit 1
