#!/bin/bash
# Build and run the isolated controller tests (needs only a C++14 compiler).
#   ./tests/run_tests.sh                 normal build
#   SANITIZE=1 ./tests/run_tests.sh      with AddressSanitizer + UndefinedBehaviorSanitizer
#   WERROR=1 ./tests/run_tests.sh        treat warnings as errors (used in CI)
set -e
here="$(cd "$(dirname "$0")" && pwd)"
binary="$(mktemp)"
trap 'rm -f "$binary"' EXIT
flags="-std=c++14 -Wall -Wextra"
[ -n "${WERROR:-}" ] && flags="$flags -Werror"
[ -n "${SANITIZE:-}" ] && flags="$flags -g -fsanitize=address,undefined -fno-sanitize-recover=undefined"
# shellcheck disable=SC2086
"${CXX:-g++}" $flags -I "$here/../pid_controller" \
  "$here/test_control.cpp" "$here/../pid_controller/pid_controller.cpp" -o "$binary"
"$binary"
