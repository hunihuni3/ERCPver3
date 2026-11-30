# Puts the tools bundled with STM32CubeIDE (compiler, CMake, Ninja, programmer) on PATH
# for this PowerShell session. Usage:  . .\tools\env.ps1
$ErrorActionPreference = 'Stop'
$plugins = Get-ChildItem 'C:\ST' -Directory -Filter 'STM32CubeIDE_*' -ErrorAction SilentlyContinue |
    Sort-Object Name | Select-Object -Last 1 |
    ForEach-Object { Join-Path $_.FullName 'STM32CubeIDE\plugins' }
if (-not $plugins -or -not (Test-Path $plugins)) {
    throw 'STM32CubeIDE was not found under C:\ST. Install it or put arm-none-eabi-gcc, cmake and ninja on PATH yourself.'
}
function Find-ToolDir([string]$pattern) {
    $d = Get-ChildItem $plugins -Directory -Filter $pattern | Sort-Object Name | Select-Object -Last 1
    if (-not $d) { throw "Tool plugin not found: $pattern" }
    Join-Path $d.FullName 'tools\bin'
}
$gcc   = Find-ToolDir 'com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*'
$cmake = Find-ToolDir 'com.st.stm32cube.ide.mcu.externaltools.cmake.*'
$ninja = Find-ToolDir 'com.st.stm32cube.ide.mcu.externaltools.ninja.*'
$prog  = Find-ToolDir 'com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.*'
$env:ARM_GCC_BIN = $gcc
$env:PATH = "$cmake;$ninja;$gcc;$prog;$env:PATH"
