#!/usr/bin/bash
# Run on the comma. Reuse a live recorder even if the original chat ended.
set -euo pipefail
umask 077
cd /data/toadpilot
if pid=$(pgrep -of '^([^ ]*/)?python3( -u)? /data/toadpilot/watch_apex.py .*--seconds' ); then
  echo "Already recording with PID $pid"
  log=$(readlink "/proc/$pid/fd/1")
  if [[ -f $log ]]; then echo "$log"; head -1 "$log"; tail -1 "$log" | cut -c1-200; fi
  exit 0
fi
if [[ $(cat /data/params/d/IsOnroad) != 1 ]]; then
  echo 'Offroad. Run again when onroad.' >&2
  exit 1
fi
log=$(mktemp /data/toadpilot/apex-watch-XXXXXXXX.log)
echo "$log"
tmux new-session -d -s apex-watch "exec ./watch_apex.sh --seconds 3600 >'$log' 2>&1"
for _ in {1..50}; do
  [[ -s $log ]] && break
  sleep .2
done
run=$(head -1 "$log")
if [[ $run != /data/toadpilot/drive-* || ! -d $run ]]; then
  tail -5 "$log" >&2
  exit 1
fi
echo "$run"
{
  date -Ins
  cat /proc/sys/kernel/random/boot_id
  git -C /data/openpilot rev-parse HEAD
  ps -eo pid,lstart,args | grep -E 'selfdrive[.]controls[.]controlsd|openpilot[.]system[.]manager[.]screenless' || true
  for tree in /data/openpilot /data/ragepilot-bench; do
    for file in selfdrive/controls/lib/ragepilot_camry.py selfdrive/toad_modeld/camry_lane_reference.py; do
      stat -c '%y %n' "$tree/$file"
      sha256sum "$tree/$file"
    done
  done
} | tee "$run/activation.txt"
