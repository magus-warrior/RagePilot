#!/usr/bin/bash
# Run from a checkout. Never start the manager in the dependency probe.
set -eo pipefail
export PYTHONPATH="$PWD"
export PYTHONDONTWRITEBYTECODE=1
python3 -c 'import cereal.messaging; import openpilot.system.manager.manager; print("Manager imports OK")'
for exe in selfdrive/ui/ui-abrasax system/camerad/camerad system/loggerd/encoderd; do
  test -x "$exe"
  deps=$(ldd "$exe")
  if grep -F 'not found' <<<"$deps"; then
    echo "Unresolved libraries in $exe" >&2
    exit 1
  fi
  echo "$exe libraries OK"
done
