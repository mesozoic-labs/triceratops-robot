#!/usr/bin/env bash
# Triceratops robot by Michael Kudlaty, Mesozoic Labs. https://github.com/mesozoic-labs/triceratops-robot
# SPDX-FileCopyrightText: 2025-2026 Michael Kudlaty
# SPDX-License-Identifier: Apache-2.0

# Builds the virtual board if it is not built yet, and starts it. Options go straight to it:
#   firmware/start_virtual_board.sh --profile leg --calibrated
#   firmware/start_virtual_board.sh --help
set -euo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
build="$here/build/virtual_board"
mkdir -p "$build"
if [ ! -x "$build/sim/virtual_board" ]; then
  echo "Building the virtual board. This takes about half a minute, and only the first time." >&2
fi
if ! { cmake -S "$here" -B "$build" -DTRIKE_TESTS=OFF && cmake --build "$build" --target virtual_board --parallel 2; } \
    > "$build/build.log" 2>&1; then
  tail -n 20 "$build/build.log" >&2
  echo "It did not build. The whole output is in $build/build.log. Needed: CMake 3.22 and a C++17 compiler." >&2
  exit 1
fi
exec "$build/sim/virtual_board" "$@"
