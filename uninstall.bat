@echo off
setlocal EnableExtensions

echo ============================================================================
echo   TrueWake - Clean Uninstaller
echo ============================================================================
echo.

set "AC_DIR=%~1"
set "AUTO_YES=0"
if /i "%~2"=="--yes" set "AUTO_YES=1"
if /i "%~2"=="-y" set "AUTO_YES=1"

set "INTERACTIVE=1"
if not "%~1"=="" set "INTERACTIVE=0"

if "%AC_DIR%"=="" call :DetectAC

if "%AC_DIR%"=="" (
  echo Could not auto-detect your Assetto Corsa folder.
  set /p "AC_DIR=Enter full path to your assettocorsa folder: "
)

if "%AC_DIR%"=="" (
  echo [ERROR] No Assetto Corsa path provided. Aborting.
  if "%INTERACTIVE%"=="1" pause
  exit /b 1
)

set "AC_DIR=%AC_DIR:"=%"
if "%AC_DIR:~-1%"=="\" set "AC_DIR=%AC_DIR:~0,-1%"

if not exist "%AC_DIR%\acs.exe" (
  echo [ERROR] Could not find acs.exe in: "%AC_DIR%"
  echo Aborting without deleting any files.
  if "%INTERACTIVE%"=="1" pause
  exit /b 1
)

set "DST_APP=%AC_DIR%\apps\lua\TrueWake"
set "DST_EXT=%AC_DIR%\extension\config\cars\common"

echo The following TrueWake files/folders will be removed:
echo   - "%DST_APP%"
echo   - "%DST_EXT%\truewake_*"
echo.

if "%AUTO_YES%"=="1" goto :DoUninstall

set /p "CONFIRM=Proceed with uninstall? [Y/N]: "
if /i not "%CONFIRM%"=="Y" (
  echo Uninstall cancelled.
  if "%INTERACTIVE%"=="1" pause
  exit /b 0
)

:DoUninstall

if exist "%DST_APP%" (
  rmdir /s /q "%DST_APP%"
  if errorlevel 1 (
    echo [ERROR] Failed to remove "%DST_APP%".
    if "%INTERACTIVE%"=="1" pause
    exit /b 1
  )
  echo Removed "%DST_APP%".
) else (
  echo Not found [already removed]: "%DST_APP%"
)

if exist "%DST_EXT%\truewake_*" (
  del /q "%DST_EXT%\truewake_*"
  if errorlevel 1 (
    echo [ERROR] Failed to remove "%DST_EXT%\truewake_*".
    if "%INTERACTIVE%"=="1" pause
    exit /b 1
  )
  echo Removed "%DST_EXT%\truewake_*".
) else (
  echo Not found [already removed]: "%DST_EXT%\truewake_*"
)

echo.
echo [SUCCESS] TrueWake has been completely removed from Assetto Corsa.
if "%INTERACTIVE%"=="1" pause
exit /b 0

:DetectAC
for /f "usebackq delims=" %%D in (`powershell -NoProfile -Command "$c=@(); try{$p=(Get-ItemProperty 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall\Steam App 244210' -EA Stop).InstallLocation; if($p){$c+=$p}}catch{}; foreach($rk in @('HKCU:\Software\Valve\Steam','HKLM:\SOFTWARE\WOW6432Node\Valve\Steam','HKLM:\SOFTWARE\Valve\Steam')){try{$sp=(Get-ItemProperty $rk -EA Stop); $s=if($sp.SteamPath){$sp.SteamPath}else{$sp.InstallPath}; if($s){$s=$s -replace '/','\'; $c+=(Join-Path $s 'steamapps\common\assettocorsa'); $v=Join-Path $s 'steamapps\libraryfolders.vdf'; if(Test-Path $v){$q=[char]34; $pat=$q+'path'+$q+'\s+'+$q+'([^'+$q+']+)'+$q; foreach($m in [regex]::Matches((Get-Content $v -Raw),$pat)){$c+=(Join-Path ($m.Groups[1].Value -replace '\\\\','\') 'steamapps\common\assettocorsa')}}}}catch{}}; $c+=@('C:\Program Files (x86)\Steam\steamapps\common\assettocorsa','C:\Program Files\Steam\steamapps\common\assettocorsa'); foreach($d in @('D','E','F','G','H')){$c+=($d+':\SteamLibrary\steamapps\common\assettocorsa'); $c+=($d+':\Steam\steamapps\common\assettocorsa')}; foreach($p in $c){if($p -and (Test-Path (Join-Path $p 'acs.exe'))){Write-Output $p; break}}" ^<nul 2^>nul`) do (
  set "AC_DIR=%%D"
  goto :eof
)
set "SAVED_PATH_FILE=%LOCALAPPDATA%\TrueWake\ac_path.txt"
if exist "%SAVED_PATH_FILE%" (
  set /p "AC_DIR="<"%SAVED_PATH_FILE%"
)
if not "%AC_DIR%"=="" if not exist "%AC_DIR%\acs.exe" set "AC_DIR="
goto :eof

for /f "tokens=2,*" %%A in ('reg query "HKCU\Software\Valve\Steam" /v SteamPath 2^>nul') do (
  set "STEAM_DIR=%%B"
)
if not defined STEAM_DIR goto :eof
set "STEAM_DIR=%STEAM_DIR:/=\%"
if exist "%STEAM_DIR%\steamapps\common\assettocorsa\acs.exe" (
  set "AC_DIR=%STEAM_DIR%\steamapps\common\assettocorsa"
)
goto :eof
