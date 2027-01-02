#!/bin/sh
# Run locally once per endpoint. Exchange only local.pem over a trusted channel.
set -eu
umask 077
dir=${1:?provide a new key directory}
mkdir "$dir"
openssl req -x509 -newkey ec -pkeyopt ec_paramgen_curve:prime256v1 -nodes -days 730 \
  -subj "/CN=ragepilot-$(openssl rand -hex 8)" -addext basicConstraints=critical,CA:FALSE \
  -keyout "$dir/local.key" -out "$dir/local.pem"
openssl x509 -in "$dir/local.pem" -noout -fingerprint -sha256
