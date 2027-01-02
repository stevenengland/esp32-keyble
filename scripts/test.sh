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
# Git is asked here: in a worktree .git points to a folder that the container does not see.
VERSION="${FIRMWARE_VERSION:-$(git --git-dir=.git describe --tags --always --dirty 2>/dev/null || true)}"
MSYS_NO_PATHCONV=1 docker run --rm \
  -v "$HOST_DIR:/workspace" \
  -v esp32-keyble-pio:/root/.platformio \
  -e PLATFORMIO_WORKSPACE_DIR=/root/.platformio/$WORKSPACE \
  -e "FIRMWARE_VERSION=$VERSION" \
  esp32-keyble-test pio "$@"
