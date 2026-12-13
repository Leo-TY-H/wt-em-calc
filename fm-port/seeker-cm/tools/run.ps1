param(
  [string]$ReferenceRepo = 'D:/Downloads/WT-FM-Reconstruction-Windows-2026-09-24/WT-FM-Reconstruction',
  [string]$LiveRepo = 'D:/Downloads/WT-FM-Reconstruction-Windows-2026-09-24/WT-FM-LIVE',
  [string]$Binary = 'D:/New folder/Games/War Thunder/win64/aces.exe',
  [string]$ToolRoot = 'D:/Downloads/WT-FM-Reconstruction-Windows-2026-09-24/tools',
  [switch]$Replay
)
$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path (Join-Path $PSScriptRoot '../../..')).Path
$python = Join-Path $ReferenceRepo '.venv/Scripts/python.exe'
$output = Join-Path $repo 'outputs/seeker-cm'
Push-Location $repo
try {
  if (-not $Replay) {
    & $python -B fm-port/seeker-cm/tools/audit.py --references $ReferenceRepo --binary $Binary --out $output
    if ($LASTEXITCODE) { throw 'Static audit failed' }
    & $python -B fm-port/seeker-cm/tools/coverage.py --references $ReferenceRepo --live $LiveRepo --out $output
    if ($LASTEXITCODE) { throw 'Coverage generation failed' }
  }
  $mode = @()
  if ($Replay) { $mode = @('--replay') }
  & $python -B fm-port/seeker-cm/tools/validate.py --references $ReferenceRepo --binary $Binary --out $output --clang (Join-Path $ToolRoot 'emsdk/upstream/bin/clang++.exe') --playwright (Join-Path $ToolRoot 'live-browser/node_modules/playwright') @mode
  if ($LASTEXITCODE) { throw 'Validation failed; inspect validation.json and retained fixtures' }
  git diff --check
  if ($LASTEXITCODE) { throw 'Whitespace check failed' }
} finally { Pop-Location }
