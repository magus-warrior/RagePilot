#!/bin/bash
# Install only as the Pi owner. Headless OS policy is an explicit, separate step.
set -euo pipefail
export PATH=/usr/bin:/bin LC_ALL=C
umask 077
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
exec /usr/bin/python3 -IB "$repo/installer/main.py" "$@"
