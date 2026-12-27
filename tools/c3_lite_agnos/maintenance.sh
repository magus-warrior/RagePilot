#!/usr/bin/bash
# Keep a new trial out of RagePilot until its runtime has been checked.
set -eu
base=/data/ragepilot-agnos-trial
slot=$(sudo -n abctl --boot_slot)
if [[ $slot == _a && $(< /VERSION) == 10.1 ]]; then
  exec "$base/continue-A"
fi
if [[ $slot == _b && $(< /VERSION) == 20.8 ]]; then
  sudo -n systemctl --no-block start NetworkManager.service || true
  if [[ $(< /data/params/d/SshEnabled) == 1 && -s /data/params/d/GithubSshKeys ]]; then
    sudo -n systemctl --no-block start ssh.service || true
  fi
  if [[ -e "$base/accepted" ]]; then
    screenless=/data/ragepilot-bench/tools/agnos_runtime/start-screenless.sh
    if [[ -f "$screenless" && -f /data/ragepilot-runtime/bench ]]; then
      bash "$screenless" || echo "Screenless startup failed. SSH maintenance remains available."
    fi
    exec sleep infinity
  fi
  # This guard starts only after Linux reaches the launcher.
  sleep 900
  if [[ ! -e "$base/accepted" && $(sudo -n abctl --boot_slot) == _b ]]; then
    result=$(sudo -n abctl --set_active 0)
    if [[ $result == *"xbl_a lun as boot lun"* ]]; then
      sync
      sudo -n systemctl reboot
    fi
  fi
fi
exec sleep infinity
