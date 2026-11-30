# Configure and build firmware.
#   .\tools\build.ps1 slave-release          build one preset
#   .\tools\build.ps1 -FromFile slave/app/main.c
#        build the board the given file belongs to (used by the editor tasks:
#        a file under slave/ builds the slave, under master/ the master,
#        anything else, e.g. common/, builds both)
# Presets: slave-release, slave-debug, master-release, master-debug.
param(
    [Parameter(Position = 0)][string]$Preset,
    [string]$FromFile
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'env.ps1')
. (Join-Path $PSScriptRoot 'board_of.ps1')
Set-Location (Split-Path $PSScriptRoot -Parent)

if ($Preset) {
    $presets = @($Preset)
} else {
    $board = Get-BoardOfFile $FromFile
    if ($board) { $presets = @("$board-release") } else { $presets = @('slave-release', 'master-release') }
}

foreach ($p in $presets) {
    Write-Host "==== build $p ====" -ForegroundColor Cyan
    cmake --preset $p
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
    cmake --build --preset $p
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }
}
exit 0
