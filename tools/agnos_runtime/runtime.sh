#!/usr/bin/bash
# Optional bench runtime. Only the manager process tree sees the older userspace.
set -eo pipefail
base=/data/ragepilot-runtime
image="$base/10.1.img"
expected=1badfe72851628d6cf9200a53a6151bb4e797b49c717141409fc57138eae388a
script=$(realpath "${BASH_SOURCE[0]}")
repo=$(realpath "$(dirname "$script")/../..")
cd "$repo"
case "${1:-check}" in
  check)
    exec bash tools/agnos_runtime/probe.sh
    ;;
  install)
    [[ $(id -u) == 0 && -f /AGNOS && -f /TICI && $(< /data/params/d/IsOnroad) == 0 && $2 == /* ]]
    [[ -f ${2:-} && ! -e "$base" && ! -L "$base" ]] || { echo 'Need a new runtime directory and a regular image file' >&2; exit 1; }
    # Keep the verified copy independent of the user-writable upload.
    mkdir -m 0755 "$base"
    trap 'rm -f "$image"; rmdir "$base" || true' EXIT
    cp --sparse=always --reflink=auto -- "$2" "$image"
    chmod 0400 "$image"
    echo "$expected  $image" | sha256sum -c -
    bash "$script" check-compat
    printf '%s\n' "$(< /VERSION)" > "$base/enabled"
    trap - EXIT
    echo 'Bench runtime enabled for the current OS. No reboot requested.'
    ;;
  check-compat|run-compat)
    [[ $(id -u) == 0 && -f /AGNOS && -f /TICI && -f "$image" && ! -L "$image" ]]
    [[ $(stat -c %u:%a "$image") == 0:400 && $(stat -c %u:%a "$base") == 0:755 ]]
    if [[ $1 == run-compat ]]; then
      [[ $(< "$base/enabled") == "$(< /VERSION)" && $(< /data/params/d/IsOnroad) == 0 ]]
    fi
    exec unshare --mount --propagation private bash "$script" private "$1"
    ;;
  private)
    [[ $(id -u) == 0 && $(readlink /proc/self/ns/mnt) != "$(readlink /proc/1/ns/mnt)" ]]
    [[ $repo == /data/* && ( $2 == check-compat || $2 == run-compat ) ]]
    root=$(mktemp -d /run/ragepilot.XXXXXXXX)
    trap 'umount -R "$root" 2>/dev/null || true; rmdir "$root" 2>/dev/null || true' EXIT
    mount -t ext4 -o loop,ro,noload,nodev,nosuid "$image" "$root"
    [[ $(< "$root/VERSION") == 10.1 ]]
    mount --bind /run "$root/run"
    for d in dev proc sys data tmp home cache persist dsp firmware; do
      if [[ -d /$d && -d "$root/$d" ]]; then
        mount --rbind "/$d" "$root/$d"
      fi
    done
    if [[ $2 == check-compat ]]; then
      # Keep dependency checks isolated from live messaging.
      mount -t tmpfs -o nosuid,nodev,mode=1777,size=128m tmpfs "$root/dev/shm"
    fi
    mount --bind /VERSION "$root/VERSION"
    # Preserve host identity and the explicit hardware profile. No service setup here.
    export RAGEPILOT_HARDWARE=standard
    unset DISABLE_DRIVER
    if [[ -f /data/ragepilot-lite ]]; then
      export RAGEPILOT_HARDWARE=lite DISABLE_DRIVER=1
    fi
    export AGNOS_VERSION="$(< /VERSION)" HOME=/home/comma
    chroot --userspec=comma:comma --groups="$(id -G comma | tr ' ' ',')" "$root" /bin/bash -ec '
      source /etc/profile
      cd "$1"
      export PYTHONPATH="$PWD"
      bash tools/agnos_runtime/probe.sh
      if [[ $2 == run-compat ]]; then
        cd system/manager
        exec ./manager.py
      fi
    ' bash "$repo" "$2"
    ;;
  *) echo 'Use check, install IMAGE, or check-compat' >&2; exit 2 ;;
esac
