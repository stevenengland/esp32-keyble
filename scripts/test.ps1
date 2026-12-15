# Runs PlatformIO in the project's Docker toolchain image.
#   scripts/test.ps1                   -> native unit tests
#   scripts/test.ps1 run -e esp32dev   -> any other pio command, e.g. the firmware build
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
docker build -q -t esp32-keyble-test (Join-Path $root 'docker') | Out-Null
$pioArgs = if ($args.Count -eq 0) { @('test', '-e', 'native') } else { $args }
# Build output stays in a Docker volume so it never mixes with a Windows .pio
# folder; one build folder per checkout so parallel worktrees don't collide.
$sha = [System.Security.Cryptography.SHA1]::Create()
$hash = ($sha.ComputeHash([System.Text.Encoding]::UTF8.GetBytes($root)) | Select-Object -First 4 | ForEach-Object { $_.ToString('x2') }) -join ''
docker run --rm `
  -v "${root}:/workspace" `
  -v esp32-keyble-pio:/root/.platformio `
  -e "PLATFORMIO_WORKSPACE_DIR=/root/.platformio/ws-$hash" `
  esp32-keyble-test pio @pioArgs
exit $LASTEXITCODE
