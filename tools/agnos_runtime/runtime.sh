#!/usr/bin/bash
# Optional bench runtime. Only the manager process tree sees the older userspace.
set -eo pipefail
base=/data/ragepilot-runtime
image="$base/10.1.img"
expected=1badfe72851628d6cf9200a53a6151bb4e797b49c717141409fc57138eae388a
script=$(realpath "${BASH_SOURCE[0]}")
repo=$(realpath "$(dirname "$script")/../..")
cd "$repo"
# Do not require a mounted legacy OS for the compact screenless installation.
if [[ ${1:-} == observe && -x /data/ragepilot-port/native/bin/python3 && -f /data/ragepilot-port/compact_screenless.sh ]]; then
  [[ $(id -u) == 0 && -f /AGNOS && -f /TICI && -f /data/ragepilot-lite ]]
  [[ $(< /VERSION) == 20.8 && $(< "$base/bench") == 20.8 && $(abctl --boot_slot) == _b && -s .ragepilot-commit ]]
  result=0
  /usr/bin/setpriv --reuid=comma --regid=comma --init-groups /usr/bin/bash /data/ragepilot-port/compact_screenless.sh || result=$?
  if [[ $result == 85 && -f /data/params/d/DoReboot && $(< /data/params/d/DoReboot) == 1 ]]; then
    systemctl reboot
  else
    exit "$result"
  fi
  exit 0
fi
case "${1:-check}" in
  check)
    exec bash tools/agnos_runtime/probe.sh
    ;;
  install|install-bench)
    [[ $(id -u) == 0 && -f /AGNOS && -f /TICI && $(< /data/params/d/IsOnroad) == 0 && $2 == /* ]]
    [[ -f ${2:-} && ! -e "$base" && ! -L "$base" ]] || { echo 'Need a new runtime directory and a regular image file' >&2; exit 1; }
    # Keep the verified copy independent of the user-writable upload.
    mkdir -m 0755 "$base"
    trap 'rm -f "$image"; rmdir "$base" || true' EXIT
    cp --sparse=always --reflink=auto -- "$2" "$image"
    chmod 0400 "$image"
    echo "$expected  $image" | sha256sum -c -
    if [[ $1 == install-bench ]]; then
      bash "$script" check-headless
      marker=bench
    else
      bash "$script" check-compat
      marker=enabled
    fi
    printf '%s\n' "$(< /VERSION)" > "$base/$marker"
    trap - EXIT
    echo "Runtime installed ($marker). No reboot requested."
    ;;
  check-compat|run-compat|check-stack|check-headless|headless|observe|check-observe)
    [[ $(id -u) == 0 && -f /AGNOS && -f /TICI && -f "$image" && ! -L "$image" ]]
    [[ $(stat -c %u:%a "$image") == 0:400 && $(stat -c %u:%a "$base") == 0:755 ]]
    if [[ $1 == run-compat ]]; then
      [[ $(< "$base/enabled") == "$(< /VERSION)" && $(< /data/params/d/IsOnroad) == 0 ]]
    fi
    if [[ $1 == *observe ]]; then
      [[ -f /data/ragepilot-lite && -f "$base/bench" && $(< "$base/bench") == 20.8 && $(< /VERSION) == 20.8 ]]
      [[ -s "$repo/.ragepilot-commit" && $(abctl --boot_slot) == _b ]]
    fi
    if [[ $1 == headless ]]; then
      marker=enabled
      if [[ -f "$base/bench" ]]; then marker=bench; fi
      [[ -s "$base/$marker" && $(< "$base/$marker") == "$(< /VERSION)" ]]
    fi
    if [[ $1 == *headless ]]; then
      [[ $(< /data/params/d/IsOnroad) == 0 && $(< /data/params/d/IsOffroad) == 1 ]]
    fi
    exec unshare --mount --propagation private bash "$script" private "$1"
    ;;
  private)
    [[ $(id -u) == 0 && $(readlink /proc/self/ns/mnt) != "$(readlink /proc/1/ns/mnt)" ]]
    [[ $repo == /data/* && ( $2 == check-compat || $2 == run-compat || $2 == check-stack || $2 == check-headless || $2 == headless || $2 == observe || $2 == check-observe ) ]]
    root=$(mktemp -d /run/ragepilot.XXXXXXXX)
    trap 'umount -R "$root" 2>/dev/null || true; rmdir "$root" 2>/dev/null || true' EXIT
    trap "exit 0" TERM INT
    mount -t ext4 -o loop,ro,noload,nodev,nosuid "$image" "$root"
    [[ $(< "$root/VERSION") == 10.1 ]]
    mount --bind /run "$root/run"
    for d in dev proc sys data tmp home cache persist dsp firmware; do
      if [[ -d /$d && -d "$root/$d" ]]; then
        mount --rbind "/$d" "$root/$d"
      fi
    done
    if [[ $2 == check-headless || $2 == check-stack || $2 == check-observe ]]; then
      # Keep dependency probes out of shared memory used by the running app.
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
    result=0
    chroot --userspec=comma:comma --groups="$(id -G comma | tr ' ' ',')" "$root" /bin/bash -ec '
      source /etc/profile
      cd "$1"
      export PYTHONPATH="$PWD"
      if [[ $2 == check-stack ]]; then
        exec python3 -Bu tools/agnos_runtime/check_stack.py
      fi
      if [[ $2 == *observe ]]; then
        export PYTHONDONTWRITEBYTECODE=1 RAGEPILOT_SCREENLESS_STATS=1 RAGEPILOT_OBSERVER=1
        export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
        if [[ $2 == check-observe ]]; then
          exec python3 -u -m openpilot.system.manager.screenless --check
        fi
        exec python3 -u -m openpilot.system.manager.screenless
      fi
      if [[ $2 == *headless ]]; then
        export PYTHONDONTWRITEBYTECODE=1
        exec python3 -u -m openpilot.system.manager.headless "$2"
      fi
      bash tools/agnos_runtime/probe.sh
      if [[ $2 == run-compat ]]; then
        cd system/manager
        exec ./manager.py
      fi
    ' bash "$repo" "$2" || result=$?
    if [[ $2 == observe && $result == 85 && -f /data/params/d/DoReboot && $(< /data/params/d/DoReboot) == 1 ]]; then
      systemctl reboot
    else
      exit "$result"
    fi
    ;;
  *) echo 'Use check, install IMAGE, check-compat, check-stack, install-bench IMAGE, check-headless, headless, check-observe, or observe' >&2; exit 2 ;;
esac
