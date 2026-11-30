# Which board does a source file belong to?  Returns 'slave', 'master' or $null.
# Used so that "build / upload what I have open" works from the editor.
function Get-BoardOfFile([string]$File) {
    if (-not $File) { return $null }
    $root = (Split-Path $PSScriptRoot -Parent)
    $rel = $File -replace '\\', '/'
    $rootFwd = ($root -replace '\\', '/').TrimEnd('/') + '/'
    if ($rel.ToLower().StartsWith($rootFwd.ToLower())) { $rel = $rel.Substring($rootFwd.Length) }
    $rel = $rel.TrimStart('./')
    if ($rel -match '^slave/') { return 'slave' }
    if ($rel -match '^master/') { return 'master' }
    return $null
}
