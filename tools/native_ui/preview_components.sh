#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p .native-preview
for test in overview marker compact; do
  g++ -std=c++17 -fPIC -I. "tools/native_ui/test_$test.cc" $(pkg-config --cflags --libs Qt5Widgets) -o ".native-preview/$test"
  (cd .native-preview && QT_QPA_PLATFORM=offscreen "./$test")
done
