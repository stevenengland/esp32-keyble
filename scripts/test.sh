#!/usr/bin/env sh
# Runs PlatformIO in the project's Docker toolchain image.
#   scripts/test.sh                 -> native unit tests
#   scripts/test.sh run -e esp32dev -> any other pio command, e.g. the firmware build
set -e
cd "$(dirname "$0")/.."
docker build -q -t esp32-keyble-test docker >/dev/null
if [ "$#" -eq 0 ]; then set -- test -e native; fi
HOST_DIR="$(pwd -W 2>/dev/null || pwd)"
# Build output stays in a Docker volume so it never mixes with a Windows .pio
# folder; one build folder per checkout so parallel worktrees don't collide.
WORKSPACE="ws-$(printf '%s' "$HOST_DIR" | cksum | cut -d' ' -f1)"
MSYS_NO_PATHCONV=1 docker run --rm \
  -v "$HOST_DIR:/workspace" \
  -v esp32-keyble-pio:/root/.platformio \
  -e PLATFORMIO_WORKSPACE_DIR=/root/.platformio/$WORKSPACE \
  esp32-keyble-test pio "$@"
