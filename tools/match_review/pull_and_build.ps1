# Copies the MatchLogger files from the Control Hub to MatchLogger\Data, then builds the review pages.
# The files are removed from the hub only after each one is on the laptop with the same size.
# Run after the robot has stopped (the logger closes its files then):
#   powershell -ExecutionPolicy Bypass -File tools\match_review\pull_and_build.ps1
# Add -KeepOnHub to leave the files on the hub.
param([switch]$KeepOnHub)

$ErrorActionPreference = 'Stop'
$root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$data = Join-Path $root 'MatchLogger\Data'
$remote = '/sdcard/FIRST/MatchLogs'
New-Item -ItemType Directory -Force $data | Out-Null

$devices = (& adb devices) | Select-Object -Skip 1 | Where-Object { $_ -match '\sdevice$' }
if (-not $devices) { throw 'No Control Hub found. Connect it with adb first.' }

# Only the logger's own files. The SDK's Match-0-*.txt logs are left alone.
$listing = & adb shell "cd $remote && stat -c '%s %n' *_samples.csv *_shots.csv *_settings.txt 2>/dev/null"
$files = @()
foreach ($line in $listing) {
    if ($line -match '^(\d+)\s+(\S+)\s*$') { $files += [pscustomobject]@{ Size = [int64]$Matches[1]; Name = $Matches[2] } }
}
if (-not $files) { Write-Host 'No MatchLogger files on the hub.' }

foreach ($f in $files) {
    & adb pull "$remote/$($f.Name)" (Join-Path $data $f.Name) | Out-Null
}

$bad = @()
foreach ($f in $files) {
    $local = Join-Path $data $f.Name
    if (-not (Test-Path $local) -or (Get-Item $local).Length -ne $f.Size) { $bad += $f.Name }
}

if ($files.Count -gt 0) {
    if ($bad.Count -gt 0) {
        Write-Warning ("These files did not copy completely, so NOTHING was deleted from the hub: " + ($bad -join ', '))
    } elseif ($KeepOnHub) {
        Write-Host "Copied $($files.Count) files. Left them on the hub (-KeepOnHub)."
    } else {
        foreach ($f in $files) { & adb shell "rm '$remote/$($f.Name)'" | Out-Null }
        Write-Host "Copied $($files.Count) files to $data and removed them from the hub."
    }
}

& py -I (Join-Path $root 'tools\match_review\match_review.py') $data
