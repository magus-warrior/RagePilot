#!/usr/bin/bash
# Install only the private app dependencies. No boot changes.
set -euo pipefail
cd "$(dirname "$0")/../.."
[[ -f /TICI && $(< /VERSION) == 20.8 && $(< /data/params/d/IsOnroad) == 0 ]]
if (( EUID != 0 )); then
  exec sudo -n unshare --mount --propagation private bash tools/agnos_runtime/build_compact.sh
fi
[[ $(readlink /proc/self/ns/mnt) != "$(readlink /proc/1/ns/mnt)" ]]
image=/data/ragepilot-runtime/10.1.img
[[ -f $image && ! -L $image && $(stat -c %u:%a "$image") == 0:400 ]]
out=/data/ragepilot-port
[[ -d $out && ! -L $out && ! -e $out/native ]]
root=$(mktemp -d /run/compact.XXXXXXXX)
trap 'umount "$root" || true; rmdir "$root"' EXIT
mount -t ext4 -o loop,ro,noload,nodev,nosuid "$image" "$root"
stage=$(runuser -u comma -- mktemp -d "$out/stage.XXXXXXXX")
runuser -u comma -- /usr/bin/python3 tools/agnos_runtime/compact.py "$root" "$stage/native"
runuser -u comma -- mv -T "$stage/native" "$out/native"
runuser -u comma -- rmdir "$stage"
