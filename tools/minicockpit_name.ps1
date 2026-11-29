# Gives the installed aircraft the name miniCOCKPIT's X-Plane plugin needs to
# drive it (src/toliss_compat.rs), or takes it off again.
#
#   powershell -ExecutionPolicy Bypass -File minicockpit_name.ps1 "G:\X-Plane 12\Aircraft\A380 for X-Plane 12\A380.acf"
#   powershell -ExecutionPolicy Bypass -File minicockpit_name.ps1 "G:\...\A380.acf" -Remove
#
# Run it with X-Plane closed, and again after the installer has updated the
# aircraft (an update brings the original .acf back). Only the `P acf/_name`
# line changes; the first run keeps a copy of the file beside it as
# <name>.acf.original.
param(
    [Parameter(Mandatory = $true)][string]$Acf,
    [switch]$Remove
)

$ErrorActionPreference = 'Stop'
$prefix = 'ToLiss Airbus A340-642 profile: '
$text = [IO.File]::ReadAllText($Acf)
$match = [regex]::Match($text, '(?m)^P acf/_name (.*?)(\r?)$')
if (-not $match.Success) {
    Write-Error "No 'P acf/_name' line in $Acf"
}
$name = $match.Groups[1].Value
if ($Remove) {
    if (-not $name.StartsWith($prefix)) { "Name is already '$name': nothing to do"; exit 0 }
    $new = $name.Substring($prefix.Length)
} else {
    if ($name.StartsWith($prefix)) { "Name is already '$name': nothing to do"; exit 0 }
    $new = $prefix + $name
}
if (-not (Test-Path -LiteralPath "$Acf.original")) {
    Copy-Item -LiteralPath $Acf -Destination "$Acf.original"
}
$line = 'P acf/_name ' + $new + $match.Groups[2].Value
$text = $text.Substring(0, $match.Index) + $line + $text.Substring($match.Index + $match.Length)
[IO.File]::WriteAllText($Acf, $text, (New-Object Text.UTF8Encoding $false))
"Name changed from '$name' to '$new'"
