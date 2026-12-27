#!/usr/bin/env bash
# Build with the unpacked ARM64 comma-deps-raylib 6.0.0.1.post121 wheel.
set -eu
src=$(realpath "$(dirname "$0")/dashboard.c")
prefix=${1:?Pass the raylib/install directory from the extracted wheel}
out=${2:?Pass the preview output directory}
mkdir -p "$out"
gcc -O2 -Wall -Wextra -Werror "$src" -I"$prefix/include" \
  "$prefix/lib/libraylib_headless.a" -lm -ldl -lpthread -o "$out/dashboard"
cd "$out"
./dashboard
