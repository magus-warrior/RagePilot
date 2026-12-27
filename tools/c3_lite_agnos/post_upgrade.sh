#!/usr/bin/env bash
# Run on the laptop, from a trusted committed checkout after accept-b.
set -euo pipefail
cd "$(dirname "$0")/../.."
host=${1:-comma}
refresh=${2:-}
[[ -z $refresh || $refresh == --refresh ]] || { echo 'Use --refresh to replace an existing app with rollback.' >&2; exit 2; }
[[ $host =~ ^[a-zA-Z0-9_][a-zA-Z0-9_.@-]*$ && $# -le 2 ]] || { echo 'Usage: post_upgrade.sh [ssh-host] [--refresh]' >&2; exit 2; }
remote=(ssh -o BatchMode=yes -o StrictHostKeyChecking=yes -o ConnectTimeout=10 "$host")
commit=$(git rev-parse --verify HEAD)
git diff --quiet HEAD -- || { echo 'Use a clean RagePilot checkout.' >&2; exit 1; }
state=$("${remote[@]}" 'bash -se' <<'CHECK'
set -euo pipefail
[[ -f /AGNOS && -f /TICI && -f /data/ragepilot-lite && $(< /VERSION) == 20.8 && $(sudo -n abctl --boot_slot) == _b ]]
[[ $(< /data/params/d/IsOffroad) == 1 && $(< /data/params/d/IsOnroad) == 0 && $(< /data/params/d/IsEngaged) != 1 ]]
[[ -x /usr/comma/run_in_app_group.sh ]]
if [[ -d /data/ragepilot-bench && -s /data/ragepilot-runtime/bench ]]; then
  echo existing
  exit 0
fi
[[ -f /data/ragepilot-agnos-trial/accepted ]]
grep -Fq '/data/ragepilot-bench/tools/agnos_runtime/start-screenless.sh' /data/continue.sh
[[ ! -e /data/ragepilot-bench && ! -L /data/ragepilot-bench ]] || { echo 'Existing app left untouched.' >&2; exit 1; }
space=$(df -B1 --output=avail /data | tail -1)
if [[ -d /data/ragepilot-runtime && -s /data/ragepilot-runtime/bench && $(< /data/ragepilot-runtime/bench) == 20.8 ]]; then
  ((space > 2*1024**3))
  echo reuse
else
  [[ ! -e /data/ragepilot-runtime && ! -L /data/ragepilot-runtime ]]
  ((space > 11*1024**3)) || { echo 'Need 11 GiB free in /data for staging.' >&2; exit 1; }
  echo install
fi
CHECK
) || { echo 'Requires accepted 20.8 B with the screenless maintenance hook, SSH, space and confirmed offroad state.' >&2; exit 1; }
if [[ $state == existing && -z $refresh ]]; then
  echo 'Existing screenless app left untouched. Checking installed version only.'
  "${remote[@]}" 'bash -se' <<'VERIFY'
cd /data/ragepilot-bench
[[ $(< /data/ragepilot-runtime/bench) == 20.8 ]]
sudo -n python3 -B tools/c3_lite_agnos/finalize.py
for check in check-headless check-stack check-compat; do
  sudo -n bash tools/agnos_runtime/runtime.sh "$check"
done
VERIFY
  exit 0
fi
[[ $state == install || $state == reuse || $state == existing ]]
if [[ $state == install ]]; then
  image=$HOME/.cache/ragepilot-agnos/10.1.img
  mkdir -p "$(dirname "$image")"
  if [[ ! -f $image ]]; then python3 tools/agnos_runtime/prepare.py "$image"; fi
  echo "1badfe72851628d6cf9200a53a6151bb4e797b49c717141409fc57138eae388a  $image" | sha256sum -c -
fi
stage=$("${remote[@]}" 'mktemp -d /data/ragepilot-post.XXXXXXXX')
[[ $stage =~ ^/data/ragepilot-post\.[a-zA-Z0-9]{8}$ ]]
echo "Staging RagePilot $commit at $host:$stage"
git archive "$commit" | "${remote[@]}" "mkdir -m 700 '$stage/app' && tar -xf - -C '$stage/app'"
"${remote[@]}" "cd '$stage/app' && sudo -n python3 -B tools/c3_lite_agnos/finalize.py"
if [[ $state == install ]]; then
  rsync -Sz --progress -e 'ssh -o BatchMode=yes -o StrictHostKeyChecking=yes' "$image" "$host:$stage/user.img"
  "${remote[@]}" "cd '$stage/app' && sudo -n bash tools/agnos_runtime/runtime.sh install-bench '$stage/user.img' && rm -- '$stage/user.img'"
fi
# The transient unit survives an interrupted SSH session during activation.
"${remote[@]}" "sudo -n systemd-run --unit=ragepilot-install --uid=comma --collect --wait --slice=app.slice /usr/bin/bash '$stage/app/tools/c3_lite_agnos/activate.sh' '$stage' '$commit' '$state'"
echo 'Wi-Fi display at https://<comma-wifi-ip>:8443/ on the same network'
echo "For settings, run ssh -NT -o ExitOnForwardFailure=yes -L 127.0.0.1:8082:127.0.0.1:8082 $host"
