# Write a built image to a board over SWD with STM32CubeProgrammer.
#   .\tools\flash.ps1 slave                  (or: master)
#   .\tools\flash.ps1 -FromFile slave/app/main.c
#        upload to the board the given file belongs to (used by the editor tasks).
#        A file outside slave/ and master/ is refused: the board cannot be guessed.
#
# The board must be powered (slave: 24 V, master: 5 V). Connect only SWCLK, SWDIO and GND.
# MAKE SURE THE ST-LINK IS ON THE BOARD YOU NAME: nothing stops the slave image from being
# written to the master board or the other way round.
# NOT YET TRIED ON HARDWARE: if the connection fails, use the STM32CubeProgrammer window and
# open build\<preset>\<board>.hex there.
# After programming, the slave firmware waits in STANDBY with the motors off (this is
# deliberate, see docs/BRINGUP.md). The reset button or a power cycle then starts it
# normally, and HOMING BEGINS AT ONCE.
param(
    [Parameter(Position = 0)][ValidateSet('slave', 'master', '')][string]$Board = '',
    [string]$FromFile,
    [string]$Preset
)
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'env.ps1')
. (Join-Path $PSScriptRoot 'board_of.ps1')

if (-not $Board) { $Board = Get-BoardOfFile $FromFile }
if (-not $Board) {
    throw "Cannot tell which board to program. Open a file under slave\ or master\ first, or run:  .\tools\flash.ps1 slave   /   .\tools\flash.ps1 master"
}
if (-not $Preset) { $Preset = "$Board-release" }

$hex = Join-Path (Split-Path $PSScriptRoot -Parent) "build\$Preset\$Board.hex"
if (-not (Test-Path $hex)) { throw "Not built yet: $hex  (run .\tools\build.ps1 $Preset)" }

$color = if ($Board -eq 'slave') { 'GREEN board (motor controller)' } else { 'RED board (control box)' }
Write-Host "==== uploading $Board firmware: the ST-LINK must be on the $color ====" -ForegroundColor Yellow
# Three-wire SWD (no NRST): connect normally and reset through the debug port.
STM32_Programmer_CLI -c port=SWD reset=SWrst -w $hex -v -rst
exit $LASTEXITCODE
