#!/usr/bin/env sh
# Runs PlatformIO in the project's Docker toolchain image.
#   scripts/test.sh                 -> native unit tests
#   scripts/test.sh run -e esp32dev -> any other pio command, e.g. the firmware build
set -e
cd "$(dirname "$0")/.."
docker build -q -t esp32-keyble-test docker >/dev/null
if [ "$#" -eq 0 ]; then set -- test -e native; fi
# Build output stays in a Docker volume so it never mixes with a Windows .pio folder.
MSYS_NO_PATHCONV=1 docker run --rm \
  -v "$(pwd -W 2>/dev/null || pwd):/workspace" \
  -v esp32-keyble-pio:/root/.platformio \
  -e PLATFORMIO_WORKSPACE_DIR=/root/.platformio/ws-esp32-keyble \
  esp32-keyble-test pio "$@"
