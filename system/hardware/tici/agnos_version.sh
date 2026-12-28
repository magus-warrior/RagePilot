# Sourced by the launcher and by the updater in the staged checkout.
# Reading this file must never start services or change any device state.
ragepilot_agnos_version() {
  local root="${1:-}" installed
  if [[ ! -f "$root/AGNOS" ]]; then
    # Development hosts have no firmware. Keep the legacy build default.
    printf '%s\n' "${AGNOS_VERSION:-10.1}"
    return
  fi
  [[ -f "$root/VERSION" && -r "$root/VERSION" ]] || return 1
  installed=$(<"$root/VERSION") || return 1
  [[ "$installed" =~ ^[0-9][a-zA-Z0-9.+_-]*$ ]] || return 1
  if [[ -n "${AGNOS_VERSION:-}" && "$AGNOS_VERSION" != "$installed" ]]; then
    echo "RagePilot requires the running AGNOS version ($installed). Use a separate firmware upgrade." >&2
    return 1
  fi
  printf '%s\n' "$installed"
}

# A compatibility image installed for one OS must not follow a slot rollback.
ragepilot_use_compat() {
  local root="${1:-}" marker="${1:-}/data/ragepilot-runtime/enabled"
  [[ -f "$root/AGNOS" && -s "$marker" && -n "${AGNOS_VERSION:-}" && $(< "$marker") == "$AGNOS_VERSION" ]]
}
