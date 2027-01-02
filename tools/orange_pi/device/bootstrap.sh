#!/bin/bash
# Run from a trusted checkout on the supported headless board image.
set -euo pipefail
export PATH=/usr/bin:/bin LC_ALL=C
umask 077
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
cd "$repo"
fail() { echo "$*" >&2; exit 1; }
if [[ ${1:-} == --dry-run ]]; then
  shift
  # The paired comma checks the exact RK model revision. A CPU install
  # can return transport receipts with no usable observations.
  exec ./install.sh --dry-run --assets "$repo/offline" "$@" --backend int8
fi
(( EUID == 0 )) || fail 'Run sudo ./bootstrap.sh [--peer /absolute/comma.pem] or ./bootstrap.sh --dry-run'
if [[ $# == 1 && $1 == --claim ]]; then
  exec runuser -u ragevision -- /home/ragevision/.local/share/ragepilot-apex/current/claim
fi
peer=/dev/null
if (( $# )); then
  [[ $# == 2 && $1 == --peer && $2 == /* && -f $2 && -s $2 ]] || fail 'Expected --peer /absolute/comma.pem'
  peer=$2
fi
[[ $(uname -m) == aarch64 && $(systemctl get-default) == multi-user.target ]] || fail 'Use the headless ARM64 board image'
systemctl is-active --quiet NetworkManager || fail 'NetworkManager must be active'
exec 9>/run/ragevision-bootstrap.lock
flock -n 9 || fail 'Setup already running'
user=ragevision
home=/home/ragevision
panel=/usr/local/bin/ragevision-panel
if ! id "$user" &>/dev/null; then
  if pgrep -f '^/usr/bin/python3 .*[/]ragepilot-dual/pi_apex.py' >/dev/null; then
    fail 'A receiver is already running on this board. Use a fresh device.'
  fi
  [[ -f offline/librknnrt.so ]] || fail 'Paired setup needs the verified INT8 assets in offline/. See CUSTOMER_SETUP.md.'
  [[ ! -e $home && ! -L $home && ! -L $panel ]] || fail 'Existing home or panel'
  if [[ -e $panel ]]; then
    cmp -s bootstrap/panel "$panel" || fail 'Existing panel'
  else
    install -Dm755 bootstrap/panel "$panel"
  fi
  useradd -m -U -G video,render -s "$panel" "$user"
fi
[[ $(getent passwd "$user" | cut -d: -f6,7) == "$home:$panel" && $(id -u "$user") != 0 ]] || fail 'Unmanaged account'
cmp -s bootstrap/panel "$panel" || fail 'Panel differs from installed version'
uid=$(id -u "$user")
runtime=/run/user/$uid
as_device() {
  runuser -u "$user" -- env -i PATH=/usr/bin:/bin HOME="$home" USER="$user" LC_ALL=C \
    XDG_RUNTIME_DIR="$runtime" DBUS_SESSION_BUS_ADDRESS="unix:path=$runtime/bus" "$@"
}
loginctl enable-linger "$user"
systemctl start "user@$uid.service"
# Avoid using tmpfs for model files.
work=$(as_device mktemp -d "$home/.bootstrap.XXXXXXXX")
trap 'as_device rm -rf -- "$work"' EXIT
files=(install.sh installer releases apex claim status.py tools units static setup detect.py partner watch-code tests vision bootstrap)
[[ ! -d offline ]] || files+=(offline)
tar --exclude='__pycache__' -cf - "${files[@]}" | as_device tar -C "$work" -xf -
as_device bash -ec 'cd "$1"; ./install.sh --backend int8; ./install.sh --check' _ "$work"
# Check what the adapter will actually load before enrollment or enabling the unit.
printf 'BACKEND=int8\n' | as_device cmp -s - "$home/.local/share/ragepilot-apex/current/inference.conf" ||
  fail 'Paired setup requires BACKEND=int8 in the verified release.'
as_device bash "$work/bootstrap/enroll" < "$peer"
dual=$home/.local/share/ragepilot-dual
unit=$home/.config/systemd/user/ragepilot-dual.service
as_device install -Dm600 "$work/bootstrap/pi_apex.py" "$dual/pi_apex.py"
as_device install -Dm600 "$work/bootstrap/ragepilot-dual.service" "$unit"
as_device systemctl --user daemon-reload
as_device systemctl --user enable ragepilot-dual.service
if as_device test -s "$home/.local/share/ragepilot-vision/keys/peer.pem"; then
  as_device systemctl --user restart ragepilot-dual.service
  sleep 3
  as_device systemctl --user is-active ragepilot-dual.service
else
  echo 'Waiting for peer. Rerun with --peer /absolute/comma.pem after trusted exchange.'
fi
echo "Pi public certificate for the comma: $home/.local/share/ragepilot-vision/keys/local.pem"
if [[ $(passwd -S "$user" | awk '{print $2}') != P && -t 0 ]]; then
  echo 'Choose the initial ragevision console password.'
  passwd "$user"
fi
echo 'Set or reset console access with sudo passwd ragevision. Log in on the attached screen for HTTPS access.'
