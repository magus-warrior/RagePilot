#!/usr/bin/bash
set -eu
cd "$(dirname "$0")/../.."
source system/hardware/tici/agnos_version.sh
root=$(mktemp -d)
trap 'rm -rf "$root"' EXIT
unset AGNOS_VERSION
[[ $(ragepilot_agnos_version "$root") == 10.1 ]]
touch "$root/AGNOS"
mkdir -p "$root/data/ragepilot-runtime"
marker="$root/data/ragepilot-runtime/enabled"

check_boot() {
  local AGNOS_VERSION
  unset AGNOS_VERSION
  echo "$1" > "$root/VERSION"
  AGNOS_VERSION=$(ragepilot_agnos_version "$root")
  [[ $AGNOS_VERSION == "$1" ]]
  if ragepilot_use_compat "$root"; then
    [[ $2 == compat ]]
  else
    [[ $2 == native ]]
  fi
}

check_boot 10.1 native
check_boot 20.8 native
echo 20.8 > "$marker"
check_boot 20.8 compat
check_boot 10.1 native
check_boot 20.8 compat
if (AGNOS_VERSION=10.1 ragepilot_agnos_version "$root") 2>/dev/null; then exit 1; fi
echo 'bad version' > "$root/VERSION"
if ragepilot_agnos_version "$root"; then exit 1; fi
rm "$root/VERSION"
if ragepilot_agnos_version "$root" 2>/dev/null; then exit 1; fi
echo 'AGNOS version and fallback checks passed'
