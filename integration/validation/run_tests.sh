#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
cxx=${CXX:-g++}
"$cxx" -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror validation/test.cpp -o "$build/strict"
"$build/strict"
"$cxx" -std=c++17 -O1 -g -Wall -Wextra -Wpedantic -fsanitize=address,undefined -fno-omit-frame-pointer validation/test.cpp -o "$build/sanitized"
ASAN_OPTIONS=detect_leaks=1 "$build/sanitized"
