# Runs the PC tests of the firmware logic inside WSL.
# This PC's code-integrity policy does not allow locally built Windows programs to run,
# so the tests are built and run with gcc in WSL (one-time setup: wsl sudo apt install -y gcc).
# Usage:  .\tools\test.ps1
$root = Split-Path $PSScriptRoot -Parent
wsl.exe --cd "$root" -- sh tests/host/run_tests.sh
exit $LASTEXITCODE
