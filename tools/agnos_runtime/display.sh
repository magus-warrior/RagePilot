# AGNOS may report a connected fixed DSI panel even with the ribbon removed.
# Use the same touchscreen bus as boot.sh, independent of event numbering.
ragepilot_display() {
  local root="${1:-}" bus="${1:-}/sys/devices/platform/soc/894000.i2c" dev event
  if [[ ! -f "$root/TICI" || ! -d "$bus" ]]; then
    echo unknown
    return
  fi
  for event in "$bus"/i2c-*/*/input/input*/event*; do
    if [[ -e "$event" ]]; then
      echo present
      return
    fi
  done
  for dev in "$bus"/i2c-*/*-0017; do
    if [[ -r "$dev/name" && $(< "$dev/name") == samsung_i2c_touch* && ! -e "$dev/driver" ]]; then
      echo missing
      return
    fi
  done
  echo unknown
}

ragepilot_screenless() {
  local attempt
  for attempt in {1..5}; do
    [[ $(ragepilot_display) == missing ]] || return 1
    sleep 1
  done
  [[ $(ragepilot_display) == missing ]]
}
