param(
  [string]$AcDir = '',
  [ValidateSet('menu', 'status', 'enable-all', 'revert-all', 'enable', 'revert')]
  [string]$Action = 'menu',
  [string]$Track = ''
)

$ErrorActionPreference = 'Stop'

$MarkerStart = '; --- TrueWake Start ---'
$MarkerEnd   = '; --- TrueWake End ---'
$CompatBlock = "; --- TrueWake Start ---`r`n[_SCRIPTING_PHYSICS]`r`nALLOW_APPS = 1`r`n; --- TrueWake End ---`r`n"

function Resolve-AcRoot {
  param([string]$Hint)

  if ($Hint -and $Hint.Trim() -ne '') {
    $clean = $Hint.Trim().Trim('"').TrimEnd('\')
    if (Test-Path (Join-Path $clean 'acs.exe')) {
      return $clean
    }
    throw "Could not find acs.exe in '$clean'."
  }

  $candidates = @(
    'C:\Program Files (x86)\Steam\steamapps\common\assettocorsa',
    'C:\Program Files\Steam\steamapps\common\assettocorsa',
    'D:\SteamLibrary\steamapps\common\assettocorsa',
    'E:\SteamLibrary\steamapps\common\assettocorsa',
    'F:\SteamLibrary\steamapps\common\assettocorsa'
  )

  try {
    $steamPath = (Get-ItemProperty -Path 'HKCU:\Software\Valve\Steam' -Name 'SteamPath' -ErrorAction Stop).SteamPath
    if ($steamPath) {
      $candidates += (Join-Path ($steamPath -replace '/', '\') 'steamapps\common\assettocorsa')
    }
  } catch {}

  foreach ($c in $candidates) {
    if (Test-Path (Join-Path $c 'acs.exe')) {
      return $c
    }
  }

  $entered = Read-Host 'Enter full path to your Assetto Corsa folder'
  $cleanEntered = $entered.Trim().Trim('"').TrimEnd('\')
  if ($cleanEntered -eq '' -or -not (Test-Path (Join-Path $cleanEntered 'acs.exe'))) {
    throw "Could not find acs.exe in '$cleanEntered'."
  }
  return $cleanEntered
}

function Test-AllowAppsEnabled {
  param([string]$Text)
  if ([string]::IsNullOrWhiteSpace($Text)) { return $false }

  $inSection = $false
  foreach ($rawLine in ($Text -split "`r?`n")) {
    $line = $rawLine.Trim()
    if ($line -eq '' -or $line.StartsWith(';') -or $line.StartsWith('#')) { continue }
    if ($line -match '^\[([^\]]+)\]') {
      $inSection = ($Matches[1].Trim().ToUpperInvariant() -eq '_SCRIPTING_PHYSICS')
      continue
    }
    if ($inSection -and $line -match '^(?i)ALLOW_APPS\s*=\s*(\d+)') {
      if ($Matches[1] -eq '1') { return $true }
    }
  }
  return $false
}

function Test-HasTrueWakeBlock {
  param([string]$Text)
  if ([string]::IsNullOrEmpty($Text)) { return $false }
  return $Text.Contains($MarkerStart)
}

function Remove-TrueWakeBlock {
  param([string]$Text)
  if ([string]::IsNullOrEmpty($Text)) { return '' }
  $normalized = $Text -replace "`r`n", "`n"
  $pattern = '(?s)\n?; --- TrueWake Start ---.*?; --- TrueWake End ---\n?'
  $stripped = [System.Text.RegularExpressions.Regex]::Replace($normalized, $pattern, "`n")
  $stripped = $stripped.Trim()
  if ($stripped -eq '') { return '' }
  return ($stripped -replace "`n", "`r`n") + "`r`n"
}

function Write-Utf8NoBom {
  param([string]$Path, [string]$Content)
  $enc = New-Object System.Text.UTF8Encoding($false)
  [System.IO.File]::WriteAllText($Path, $Content, $enc)
}

function Get-TrackList {
  param([string]$TracksDir)
  Get-ChildItem -Path $TracksDir -Directory | Sort-Object Name
}

function Show-TrackStatus {
  param([string]$TracksDir)
  $tracks = Get-TrackList -TracksDir $TracksDir
  Write-Host ''
  Write-Host ("Tracks in {0} ({1} total):" -f $TracksDir, $tracks.Count) -ForegroundColor Cyan
  foreach ($t in $tracks) {
    $cfgPath = Join-Path $t.FullName 'extension\ext_config.ini'
    $text = if (Test-Path $cfgPath) { [System.IO.File]::ReadAllText($cfgPath) } else { '' }
    $ok = Test-AllowAppsEnabled -Text $text
    $tw = Test-HasTrueWakeBlock -Text $text
    if ($ok -and $tw) {
      Write-Host ("  [OK - TrueWake]  {0}" -f $t.Name) -ForegroundColor Green
    } elseif ($ok) {
      Write-Host ("  [OK - Native]    {0}" -f $t.Name) -ForegroundColor Green
    } else {
      Write-Host ("  [NEEDS OPT-IN]   {0}" -f $t.Name) -ForegroundColor Yellow
    }
  }
  Write-Host ''
}

function Enable-TrackCompat {
  param([string]$TrackDir, [string]$TrackName)
  $extDir = Join-Path $TrackDir 'extension'
  $cfgPath = Join-Path $extDir 'ext_config.ini'
  $existing = if (Test-Path $cfgPath) { [System.IO.File]::ReadAllText($cfgPath) } else { '' }

  if ((Test-AllowAppsEnabled -Text $existing) -and -not (Test-HasTrueWakeBlock -Text $existing)) {
    Write-Host ("  [SKIP] {0} already allows physics apps natively." -f $TrackName) -ForegroundColor DarkGray
    return 'skipped'
  }
  if ((Test-AllowAppsEnabled -Text $existing) -and (Test-HasTrueWakeBlock -Text $existing)) {
    Write-Host ("  [SKIP] {0} already enabled by TrueWake." -f $TrackName) -ForegroundColor DarkGray
    return 'skipped'
  }

  if (-not (Test-Path $extDir)) {
    New-Item -ItemType Directory -Path $extDir -Force | Out-Null
  }

  $cleanBase = Remove-TrueWakeBlock -Text $existing
  $updated = if ($cleanBase -ne '') {
    $cleanBase + "`r`n" + $CompatBlock
  } else {
    $CompatBlock
  }

  Write-Utf8NoBom -Path $cfgPath -Content $updated
  Write-Host ("  [ENABLED] {0}" -f $TrackName) -ForegroundColor Green
  return 'enabled'
}

function Revert-TrackCompat {
  param([string]$TrackDir, [string]$TrackName)
  $cfgPath = Join-Path $TrackDir 'extension\ext_config.ini'
  if (-not (Test-Path $cfgPath)) { return 'none' }

  $existing = [System.IO.File]::ReadAllText($cfgPath)
  if (-not (Test-HasTrueWakeBlock -Text $existing)) {
    return 'none'
  }

  $cleaned = Remove-TrueWakeBlock -Text $existing
  if ($cleaned -eq '') {
    Remove-Item -Path $cfgPath -Force
    Write-Host ("  [REVERTED] {0} (removed empty ext_config.ini)" -f $TrackName) -ForegroundColor Cyan
  } else {
    Write-Utf8NoBom -Path $cfgPath -Content $cleaned
    Write-Host ("  [REVERTED] {0} (removed TrueWake block, kept existing config)" -f $TrackName) -ForegroundColor Cyan
  }
  return 'reverted'
}

function Enable-AllTracks {
  param([string]$TracksDir)
  $tracks = Get-TrackList -TracksDir $TracksDir
  $enabled = 0
  $skipped = 0
  foreach ($t in $tracks) {
    $res = Enable-TrackCompat -TrackDir $t.FullName -TrackName $t.Name
    if ($res -eq 'enabled') { $enabled++ } else { $skipped++ }
  }
  Write-Host ("Done: {0} track(s) enabled, {1} already compatible." -f $enabled, $skipped) -ForegroundColor Cyan
}

function Revert-AllTracks {
  param([string]$TracksDir)
  $tracks = Get-TrackList -TracksDir $TracksDir
  $reverted = 0
  foreach ($t in $tracks) {
    $res = Revert-TrackCompat -TrackDir $t.FullName -TrackName $t.Name
    if ($res -eq 'reverted') { $reverted++ }
  }
  Write-Host ("Done: {0} track(s) reverted." -f $reverted) -ForegroundColor Cyan
}

function Select-TrackPrompt {
  param([string]$TracksDir)
  $tracks = Get-TrackList -TracksDir $TracksDir
  if ($tracks.Count -eq 0) {
    Write-Host 'No tracks found.' -ForegroundColor Yellow
    return $null
  }
  for ($i = 0; $i -lt $tracks.Count; $i++) {
    Write-Host ("  [{0}] {1}" -f ($i + 1), $tracks[$i].Name)
  }
  $pick = Read-Host 'Enter track number or exact folder name (blank to cancel)'
  if ([string]::IsNullOrWhiteSpace($pick)) { return $null }
  $num = 0
  if ([int]::TryParse($pick.Trim(), [ref]$num)) {
    if ($num -ge 1 -and $num -le $tracks.Count) {
      return $tracks[$num - 1]
    }
    return $null
  }
  $match = $tracks | Where-Object { $_.Name -ieq $pick.Trim() } | Select-Object -First 1
  return $match
}

$acRoot = Resolve-AcRoot -Hint $AcDir
$tracksDir = Join-Path $acRoot 'content\tracks'
if (-not (Test-Path $tracksDir)) {
  throw "Tracks directory not found: $tracksDir"
}

Write-Host "Assetto Corsa: $acRoot" -ForegroundColor Cyan

switch ($Action) {
  'status' {
    Show-TrackStatus -TracksDir $tracksDir
  }
  'enable-all' {
    Enable-AllTracks -TracksDir $tracksDir
  }
  'revert-all' {
    Revert-AllTracks -TracksDir $tracksDir
  }
  'enable' {
    if ([string]::IsNullOrWhiteSpace($Track)) { throw '-Track is required for -Action enable' }
    $dir = Join-Path $tracksDir $Track
    if (-not (Test-Path $dir)) { throw "Track folder not found: $dir" }
    [void](Enable-TrackCompat -TrackDir $dir -TrackName $Track)
  }
  'revert' {
    if ([string]::IsNullOrWhiteSpace($Track)) { throw '-Track is required for -Action revert' }
    $dir = Join-Path $tracksDir $Track
    if (-not (Test-Path $dir)) { throw "Track folder not found: $dir" }
    [void](Revert-TrackCompat -TrackDir $dir -TrackName $Track)
  }
  'menu' {
    while ($true) {
      Write-Host ''
      Write-Host '============================================================'
      Write-Host '  TrueWake - Track Physics Compatibility Manager'
      Write-Host '============================================================'
      Write-Host '  [1] Show track compatibility status'
      Write-Host '  [2] Enable TrueWake physics on ONE track'
      Write-Host '  [3] Enable TrueWake physics on ALL tracks'
      Write-Host '  [4] Revert TrueWake block on ONE track'
      Write-Host '  [5] Revert TrueWake block on ALL tracks'
      Write-Host '  [Q] Quit'
      Write-Host ''
      $choice = (Read-Host 'Select an option').Trim().ToUpperInvariant()
      switch ($choice) {
        '1' { Show-TrackStatus -TracksDir $tracksDir }
        '2' {
          $t = Select-TrackPrompt -TracksDir $tracksDir
          if ($t) { [void](Enable-TrackCompat -TrackDir $t.FullName -TrackName $t.Name) }
          else { Write-Host 'Cancelled or track not found.' -ForegroundColor Yellow }
        }
        '3' { Enable-AllTracks -TracksDir $tracksDir }
        '4' {
          $t = Select-TrackPrompt -TracksDir $tracksDir
          if ($t) { [void](Revert-TrackCompat -TrackDir $t.FullName -TrackName $t.Name) }
          else { Write-Host 'Cancelled or track not found.' -ForegroundColor Yellow }
        }
        '5' { Revert-AllTracks -TracksDir $tracksDir }
        'Q' { return }
        default { Write-Host 'Invalid choice.' -ForegroundColor Yellow }
      }
    }
  }
}
