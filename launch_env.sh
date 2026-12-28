#!/usr/bin/bash

# Keep the OS already installed on this device, including a fallback slot.
source "$(dirname "${BASH_SOURCE[0]}")/system/hardware/tici/agnos_version.sh" || return 1
AGNOS_VERSION=$(ragepilot_agnos_version) || return 1
export AGNOS_VERSION

# Only explicitly configured Lite devices lack both the cabin camera and audio.
export RAGEPILOT_HARDWARE=standard
if [ -f /TICI ] && [ -f /data/ragepilot-lite ]; then
  export RAGEPILOT_HARDWARE=lite
  export DISABLE_DRIVER=1
fi

# Keep existing installations and maintenance scripts on one data tree.
if [ -d /data/toadpilot ] && [ ! -e /data/ragepilot ] && [ ! -L /data/ragepilot ]; then
  ln -s /data/toadpilot /data/ragepilot
fi

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1
export ATHENA_HOST='wss://athena.konik.ai'
export API_HOST='https://api.konik.ai'
export MAPBOX_TOKEN="${MAPBOX_TOKEN:-}"


export STAGING_ROOT="/data/safe_staging"

# Keep the loopback window API separate from the driving manager so a parked
# diagnostic handover can stop/restore that manager without killing the API.
# Runtime registration works with AGNOS's read-only /etc; this saved launcher
# registers it again after a device reboot. Failure must not block driving boot.
TOAD_WINDOW_API_UNIT="/data/openpilot/selfdrive/frogpilot/window_control/toad-window-api.service"
if [ -f /TICI ] && [ -f "$TOAD_WINDOW_API_UNIT" ]; then
  sudo -n systemctl --no-block enable --runtime --now "$TOAD_WINDOW_API_UNIT" >/dev/null 2>&1 || true
fi
unset TOAD_WINDOW_API_UNIT

# Run Hal separately so certificate setup cannot delay the driving manager.
HAL_UNIT="/data/openpilot/selfdrive/frogpilot/fleetmanager/ragepilot-hal.service"
if [ -f /TICI ] && [ -f "$HAL_UNIT" ]; then
  sudo -n systemctl --no-block enable --runtime --now "$HAL_UNIT" >/dev/null 2>&1 || true
fi
unset HAL_UNIT
