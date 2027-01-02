#!/usr/bin/env bash
# Provision ONE pair over a trusted setup connection. SSH is never used at runtime.
set -euo pipefail
umask 077
cd "$(dirname "$0")"
[[ $# == 3 && $1 =~ ^[a-z_][a-z0-9_-]*$ && $2 == /* && $3 == /* ]] || {
  echo "usage: bash provision.sh PI_USER /absolute/setup-key /absolute/verified-known-hosts" >&2
  exit 2
}
keys=/data/ragepilot-vision
peer=(ssh -F /dev/null -b 10.77.5.1 -i "$2" -o IdentitiesOnly=yes -o BatchMode=yes
  -o ConnectTimeout=5 -o StrictHostKeyChecking=yes -o UserKnownHostsFile="$3"
  -o GlobalKnownHostsFile=/dev/null -o UpdateHostKeys=no "$1@10.77.5.2")
ip route get 10.77.5.2 | grep -q 'dev usb0 .*src 10.77.5.1'
remote='set -eu; umask 077; dir=$HOME/.local/share/ragepilot-vision; '
pi_time=$("${peer[@]}" "${remote}"'python3 -c "import sys; assert sys.version_info >= (3, 11)"; command -v openssl >/dev/null; date +%s')
delta=$(( $(date +%s) - pi_time ))
(( delta >= -60 && delta <= 60 )) || { echo "Synchronize both clocks before pairing" >&2; exit 1; }
if [[ ! -e $keys ]]; then
  sh pair.sh "$keys"
fi
# Never overwrite an enrolled peer, including if setup was interrupted halfway.
test -s "$keys/local.key" && test -s "$keys/local.pem" || exit 1
"${peer[@]}" "${remote}"'mkdir -p "$dir"; cd "$dir"; tar xf -; if [ ! -e keys ]; then sh pair.sh keys; fi' \
  < <(tar cf - pair.sh bridge.py ragepilot-vision.service)
tmp=$(mktemp "$keys/peer.XXXXXX")
trap 'rm -f "$tmp"' EXIT
"${peer[@]}" "${remote}"'cat "$dir/keys/local.pem"' > "$tmp"
openssl x509 -in "$tmp" -noout -checkend 86400 -fingerprint -sha256
if [[ -e $keys/peer.pem ]]; then
  cmp "$tmp" "$keys/peer.pem"
fi
"${peer[@]}" "${remote}"'
  cd "$dir/keys"
  test -s local.key
  tmp=$(mktemp ./peer.XXXXXX)
  cat > "$tmp"
  openssl x509 -in "$tmp" -noout -checkend 86400 -fingerprint -sha256
  if [ -e peer.pem ]; then cmp "$tmp" peer.pem; else ln "$tmp" peer.pem; fi
  rm "$tmp"
' < "$keys/local.pem"
if [[ ! -e $keys/peer.pem ]]; then ln "$tmp" "$keys/peer.pem"; fi
echo 'Pair installed. Start the receiver and verify USB before enabling automatic startup.'
