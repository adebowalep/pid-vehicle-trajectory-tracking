#!/bin/bash
# Build and run the isolated controller tests (needs only g++).
set -e
here="$(cd "$(dirname "$0")" && pwd)"
binary="$(mktemp)"
trap 'rm -f "$binary"' EXIT
"${CXX:-g++}" -std=c++14 -Wall -Wextra -I "$here/../pid_controller" \
  "$here/test_control.cpp" "$here/../pid_controller/pid_controller.cpp" -o "$binary"
"$binary"
