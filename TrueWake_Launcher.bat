@echo off
setlocal EnableExtensions

set "ROOT=%~dp0"
if "%ROOT:~-1%"=="\" set "ROOT=%ROOT:~0,-1%"
set "SRC_ROOT=%ROOT%\src"
set "SRC_APP=%SRC_ROOT%\apps\lua\TrueWake"
set "SRC_EXT=%SRC_ROOT%\extension\config\cars\common"
set "SAVED_CFG_DIR=%LOCALAPPDATA%\TrueWake"
set "SAVED_PATH_FILE=%SAVED_CFG_DIR%\ac_path.txt"

set "ACTION=%~1"
set "AC_DIR=%~2"
set "AC_SOURCE=Not Set"
set "CLI_MODE=0"
if not "%ACTION%"=="" set "CLI_MODE=1"

if not "%AC_DIR%"=="" (
  set "AC_SOURCE=CLI"
  call :NormalizeAcDir
) else (
  call :DetectAC
)

if /i "%ACTION%"=="--prep" goto :DoPrep
if /i "%ACTION%"=="--deploy" goto :DoDeploy
if /i "%ACTION%"=="--bake-all" goto :DoBakeAll
if /i "%ACTION%"=="--sidecar-hidden" goto :DoSidecarHidden
if /i "%ACTION%"=="--sidecar-stop" goto :DoSidecarStop
if /i "%ACTION%"=="--analyze" goto :DoAnalyze
if /i "%ACTION%"=="--test" goto :DoTests
if /i "%ACTION%"=="--package-logs" goto :DoPackageLogs

if "%AC_DIR%"=="" (
  echo ============================================================================
  echo   TrueWake v5.3 - First-Time Setup
  echo ============================================================================
  echo   Assetto Corsa was not found in default Steam library folders.
  echo   Please enter your custom Assetto Corsa folder ^(where acs.exe is located^),
  echo   or press Enter to open the menu and set it later with [C].
  echo.
  call :PromptAcDir
)

:Menu
cls
echo ============================================================================
echo   TrueWake v5.3 - All-In-One Installer, Pre-Baker and Telemetry Launcher
echo ============================================================================
if "%AC_DIR%"=="" goto :MenuNoAc
echo   Assetto Corsa Dir: %AC_DIR% [%AC_SOURCE%]
goto :MenuOptions
:MenuNoAc
echo   Assetto Corsa Dir: [NOT SET] - Press C to set your custom AC folder
:MenuOptions
echo.
echo   [1] ONE-CLICK INSTALL / UPDATE ^(Then Just Launch Assetto Corsa!^)
echo       ^(Prepares audio, 3D LBM wake fields and missing car LUTs, then installs to AC^)
echo   [2] Re-Bake ALL Installed Cars and 3D LBM Wake Fields ^(Read-Only^) + Install
echo   [3] Pre-Bake Single Car + Install
echo   [4] Start Hidden Live CFD Auto-Daemon ^(Optional, Zero Window, Auto-Sleeps^)
echo   [5] Stop Hidden Live CFD Auto-Daemon
echo   [6] Track Physics Compatibility Manager ^(ALLOW_APPS=1^)
echo   [7] Post-Run Telemetry Analyzer ^(Interactive HTML Report^)
echo   [8] Run Offline Verification Suite
echo   [9] Uninstall TrueWake Cleanly
echo   [C] Change / Set Custom Assetto Corsa Directory ^(or type auto for Steam^)
echo   [L] Package Logs for Bug Report ^(zip to Desktop^)
echo   [0] Exit
echo.
set "CHOICE="
set /p "CHOICE=Select option [0-9, C, L]: " || exit /b 0

if "%CHOICE%"=="1" goto :DoPrep
if "%CHOICE%"=="2" goto :DoBakeAll
if "%CHOICE%"=="3" goto :DoBakeSingle
if "%CHOICE%"=="4" goto :DoSidecarHidden
if "%CHOICE%"=="5" goto :DoSidecarStop
if "%CHOICE%"=="6" goto :DoTrackCompat
if "%CHOICE%"=="7" goto :DoAnalyze
if "%CHOICE%"=="8" goto :DoTests
if "%CHOICE%"=="9" goto :DoUninstall
if /i "%CHOICE%"=="C" goto :DoSetAcDir
if /i "%CHOICE%"=="L" goto :DoPackageLogs
if "%CHOICE%"=="0" exit /b 0
goto :Menu

:DoSetAcDir
echo.
call :PromptAcDir
goto :Menu

:DoPrep
echo.
call :EnsureAcDir
if errorlevel 1 (
  if "%CLI_MODE%"=="1" exit /b 1
  pause
  goto :Menu
)
echo [1/4] Checking procedural wake audio assets...
if not exist "%SRC_APP%\audio\wake_buffet.wav" (
  python "%ROOT%\tools\generate_audio_assets.py"
) else (
  echo       Audio WAV assets ready.
)
echo [2/4] Checking pre-baked 256x256x4 GPU 3D LBM wake fields...
if not exist "%SRC_APP%\wake_fields\formula_modern.lua" (
  python "%ROOT%\tools\bake_wake_fields.py"
) else (
  echo       Pre-baked 3D LBM wake fields ready.
)
echo [3/4] Baking any missing car 4D LUTs ^(read-only^)...
python "%ROOT%\tools\bake_car_aero.py" --all --missing-only --ac-dir "%AC_DIR%"
echo [4/4] Installing TrueWake v5.3 into Assetto Corsa...
call :DeployCore
set "EC=%ERRORLEVEL%"
if "%CLI_MODE%"=="1" exit /b %EC%
echo.
if "%EC%"=="0" (
  echo [READY] Close this window and just launch Assetto Corsa!
  echo         Everything runs automatically inside the game with ZERO scripts open.
)
pause
goto :Menu

:DoBakeAll
echo.
call :EnsureAcDir
if errorlevel 1 (
  if "%CLI_MODE%"=="1" exit /b 1
  pause
  goto :Menu
)
echo [1/3] Baking 256x256x4 GPU 3D LBM wake fields...
python "%ROOT%\tools\bake_wake_fields.py"
if errorlevel 1 (
  if "%CLI_MODE%"=="1" exit /b 1
  pause
  goto :Menu
)
echo [2/3] Baking ALL cars in "%AC_DIR%\content\cars" ^(Strictly Read-Only^)...
python "%ROOT%\tools\bake_car_aero.py" --all --ac-dir "%AC_DIR%"
if errorlevel 1 (
  if "%CLI_MODE%"=="1" exit /b 1
  pause
  goto :Menu
)
echo [3/3] Installing updated LUTs to Assetto Corsa...
call :DeployCore
set "EC=%ERRORLEVEL%"
if "%CLI_MODE%"=="1" exit /b %EC%
pause
goto :Menu

:DoBakeSingle
echo.
call :EnsureAcDir
if errorlevel 1 (
  pause
  goto :Menu
)
set "CAR_ID="
set /p "CAR_ID=Enter car folder name (e.g. rss_formula_hybrid_2020): "
if "%CAR_ID%"=="" goto :Menu
python "%ROOT%\tools\bake_car_aero.py" --car "%CAR_ID%" --ac-dir "%AC_DIR%"
if not errorlevel 1 call :DeployCore
pause
goto :Menu

:DoDeploy
echo.
call :EnsureAcDir
if errorlevel 1 (
  if "%CLI_MODE%"=="1" exit /b 1
  pause
  goto :Menu
)
call :DeployCore
set "EC=%ERRORLEVEL%"
if "%CLI_MODE%"=="1" exit /b %EC%
pause
goto :Menu

:DoSidecarHidden
echo.
echo Launching hidden auto-sleeping CFD daemon ^(pythonw.exe --auto-idle^)...
start "" /b pythonw "%ROOT%\tools\cfd_sidecar.py" --res auto --auto-idle
echo [STARTED] Hidden daemon sleeps at 0%% GPU when AC is closed and wakes on track automatically.
if "%CLI_MODE%"=="1" exit /b 0
pause
goto :Menu

:DoSidecarStop
echo.
powershell -NoProfile -Command "Get-CimInstance Win32_Process | Where-Object { $_.CommandLine -like '*cfd_sidecar.py*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force; Write-Output ('Stopped PID ' + $_.ProcessId) }" <nul
if "%CLI_MODE%"=="1" exit /b 0
pause
goto :Menu

:DoTrackCompat
echo.
if not "%AC_DIR%"=="" if exist "%AC_DIR%\acs.exe" (
  call "%ROOT%\track_compat.bat" -AcDir "%AC_DIR%"
) else (
  call "%ROOT%\track_compat.bat"
)
goto :Menu

:DoAnalyze
echo.
python "%ROOT%\tools\analyze_telemetry.py"
set "EC=%ERRORLEVEL%"
if "%CLI_MODE%"=="1" exit /b %EC%
pause
goto :Menu

:DoTests
echo.
python "%ROOT%\tests\run_v4_tests.py"
set "EC=%ERRORLEVEL%"
if "%CLI_MODE%"=="1" exit /b %EC%
pause
goto :Menu

:DoPackageLogs
echo.
echo Packaging TrueWake logs for a bug report...
powershell -NoProfile -Command "$d=Join-Path ([Environment]::GetFolderPath('MyDocuments')) 'Assetto Corsa\logs'; $names=@('truewake_telemetry.csv','truewake_multicar.csv','custom_shaders_patch.log','truewake_autotest_report.txt','truewake_calibration_report.txt'); $tmp=Join-Path $env:TEMP ('TrueWake_Logs_'+[guid]::NewGuid().ToString('N')); New-Item -ItemType Directory -Path $tmp -Force | Out-Null; $n=0; foreach($x in $names){ $p=Join-Path $d $x; if(Test-Path $p){ try { Copy-Item $p $tmp -Force -ErrorAction Stop; $n++ } catch { Write-Output ('Skipped (file in use): '+$x) } } }; if($n -eq 0){ Remove-Item $tmp -Recurse -Force; Write-Output ('No TrueWake logs found in '+$d); exit 1 }; $z=Join-Path ([Environment]::GetFolderPath('Desktop')) ('TrueWake_Logs_'+(Get-Date -Format 'yyyyMMdd_HHmm')+'.zip'); Compress-Archive -Path (Join-Path $tmp '*') -DestinationPath $z -Force; Remove-Item $tmp -Recurse -Force; $mb=[math]::Round((Get-Item $z).Length/1MB,2); Write-Output ('Saved '+$n+' file(s) to: '+$z+' ('+$mb+' MB)')" <nul
set "EC=%ERRORLEVEL%"
if "%CLI_MODE%"=="1" exit /b %EC%
if "%EC%"=="0" (
  echo.
  echo Upload that zip to Google Drive, Dropbox or WeTransfer and post the link
  echo in the TrueWake thread, along with the car, track and what felt wrong.
)
pause
goto :Menu

:DoUninstall
echo.
if not "%AC_DIR%"=="" if exist "%AC_DIR%\acs.exe" (
  call "%ROOT%\uninstall.bat" "%AC_DIR%"
) else (
  call "%ROOT%\uninstall.bat"
)
pause
goto :Menu

:DeployCore
for %%F in (
  "%SRC_APP%\manifest.ini"
  "%SRC_APP%\TrueWake.lua"
  "%SRC_APP%\wake_math.lua"
  "%SRC_APP%\car_profiles.lua"
  "%SRC_APP%\aero_advanced.lua"
  "%SRC_APP%\vpm_solver.lua"
  "%SRC_APP%\aero_sysid.lua"
  "%SRC_APP%\gpu_fluid.lua"
  "%SRC_APP%\baked_cfd.lua"
  "%SRC_APP%\sensory_fx.lua"
  "%SRC_APP%\telemetry_logger.lua"
  "%SRC_APP%\truewake_worker.lua"
  "%SRC_APP%\auto_sim.lua"
  "%SRC_EXT%\truewake_hook.ini"
  "%SRC_EXT%\truewake_bridge.lua"
) do (
  if not exist "%%~F" (
    echo [ERROR] Missing source file: %%~F
    exit /b 1
  )
)

if "%AC_DIR%"=="" goto :MissingAcError
if not exist "%AC_DIR%\acs.exe" goto :MissingAcError

echo Target Assetto Corsa directory:
echo   %AC_DIR%
echo Copying ONLY TrueWake self-contained CSP files ^(content\cars untouched^)...

set "DST_APP=%AC_DIR%\apps\lua\TrueWake"
set "DST_EXT=%AC_DIR%\extension\config\cars\common"

if not exist "%DST_APP%" mkdir "%DST_APP%"
if errorlevel 1 goto :DeployFailed
if exist "%DST_APP%\rls_cache" rmdir /s /q "%DST_APP%\rls_cache"
if not exist "%DST_EXT%" mkdir "%DST_EXT%"
if errorlevel 1 goto :DeployFailed

for %%F in (
  manifest.ini
  TrueWake.lua
  wake_math.lua
  car_profiles.lua
  aero_advanced.lua
  vpm_solver.lua
  aero_sysid.lua
  gpu_fluid.lua
  baked_cfd.lua
  sensory_fx.lua
  telemetry_logger.lua
  truewake_worker.lua
  auto_sim.lua
) do (
  copy /y "%SRC_APP%\%%F" "%DST_APP%\" >nul
  if errorlevel 1 goto :DeployFailed
)

if exist "%SRC_APP%\car_luts\*.lua" (
  if not exist "%DST_APP%\car_luts" mkdir "%DST_APP%\car_luts"
  if errorlevel 1 goto :DeployFailed
  copy /y "%SRC_APP%\car_luts\*.lua" "%DST_APP%\car_luts\" >nul
  if errorlevel 1 goto :DeployFailed
)

if exist "%SRC_APP%\audio\*.wav" (
  if not exist "%DST_APP%\audio" mkdir "%DST_APP%\audio"
  if errorlevel 1 goto :DeployFailed
  copy /y "%SRC_APP%\audio\*.wav" "%DST_APP%\audio\" >nul
  if errorlevel 1 goto :DeployFailed
)

if exist "%SRC_APP%\wake_fields\*.lua" (
  if not exist "%DST_APP%\wake_fields" mkdir "%DST_APP%\wake_fields"
  if errorlevel 1 goto :DeployFailed
  copy /y "%SRC_APP%\wake_fields\*.lua" "%DST_APP%\wake_fields\" >nul
  if errorlevel 1 goto :DeployFailed
)

if exist "%SRC_APP%\benchmark_expected.lua" (
  copy /y "%SRC_APP%\benchmark_expected.lua" "%DST_APP%\" >nul
  if errorlevel 1 goto :DeployFailed
)

copy /y "%SRC_EXT%\truewake_hook.ini" "%DST_EXT%\" >nul
if errorlevel 1 goto :DeployFailed
copy /y "%SRC_EXT%\truewake_bridge.lua" "%DST_EXT%\" >nul
if errorlevel 1 goto :DeployFailed

echo.
echo [SUCCESS] TrueWake installed cleanly!
echo   App installed to:    %DST_APP%
echo   Bridge installed to: %DST_EXT%\truewake_*
exit /b 0

:MissingAcError
echo [ERROR] Could not find acs.exe in: "%AC_DIR%"
echo Please set AC_DIR to your Assetto Corsa root directory.
exit /b 1

:DeployFailed
echo [ERROR] File copy failed. Check folder permissions or run as Administrator.
exit /b 1

:NormalizeAcDir
if "%AC_DIR%"=="" goto :eof
set "AC_DIR=%AC_DIR:"=%"
if "%AC_DIR%"=="" goto :eof
if "%AC_DIR:~-1%"=="\" set "AC_DIR=%AC_DIR:~0,-1%"
goto :eof

:EnsureAcDir
if not "%AC_DIR%"=="" if exist "%AC_DIR%\acs.exe" exit /b 0
if "%CLI_MODE%"=="1" goto :MissingAcError
echo [INFO] Assetto Corsa directory is not set or missing acs.exe.
call :PromptAcDir
if not "%AC_DIR%"=="" if exist "%AC_DIR%\acs.exe" exit /b 0
exit /b 1

:PromptAcDir
set "NEW_DIR="
set /p "NEW_DIR=Assetto Corsa folder path (or 'auto' for Steam, Enter to cancel): "
if "%NEW_DIR%"=="" goto :eof
if /i "%NEW_DIR%"=="auto" goto :PromptAutoSteam
set "NEW_DIR=%NEW_DIR:"=%"
if not "%NEW_DIR%"=="" if "%NEW_DIR:~-1%"=="\" set "NEW_DIR=%NEW_DIR:~0,-1%"
if exist "%NEW_DIR%\acs.exe" goto :SaveCustomAcDir
echo [ERROR] Could not find acs.exe in: "%NEW_DIR%"
goto :PromptAcDir

:PromptAutoSteam
set "AC_DIR="
set "AC_SOURCE=Not Set"
call :DetectSteamOnly
if not "%AC_DIR%"=="" (
  echo [OK] Found Steam Assetto Corsa: %AC_DIR%
  goto :eof
)
echo [WARN] Assetto Corsa was not found in Steam folders.
pause
goto :eof

:SaveCustomAcDir
set "AC_DIR=%NEW_DIR%"
set "AC_SOURCE=Custom - Saved"
if not exist "%SAVED_CFG_DIR%" mkdir "%SAVED_CFG_DIR%" >nul 2>&1
>"%SAVED_PATH_FILE%" echo(%NEW_DIR%
echo [OK] Saved custom Assetto Corsa folder: %AC_DIR%
goto :eof

:DetectAC
call :DetectSteamOnly
if not "%AC_DIR%"=="" goto :eof
if not exist "%SAVED_PATH_FILE%" goto :eof
set "SAVED_LINE="
set /p "SAVED_LINE="<"%SAVED_PATH_FILE%"
if "%SAVED_LINE%"=="" goto :eof
set "SAVED_LINE=%SAVED_LINE:"=%"
if not "%SAVED_LINE%"=="" if "%SAVED_LINE:~-1%"==" " set "SAVED_LINE=%SAVED_LINE:~0,-1%"
if not exist "%SAVED_LINE%\acs.exe" goto :eof
set "AC_DIR=%SAVED_LINE%"
set "AC_SOURCE=Custom - Saved"
goto :eof

:DetectSteamOnly
set "AC_DIR="
set "AC_SOURCE=Not Set"
for /f "usebackq delims=" %%D in (`powershell -NoProfile -Command "$c=@(); try{$p=(Get-ItemProperty 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall\Steam App 244210' -EA Stop).InstallLocation; if($p){$c+=$p}}catch{}; foreach($rk in @('HKCU:\Software\Valve\Steam','HKLM:\SOFTWARE\WOW6432Node\Valve\Steam','HKLM:\SOFTWARE\Valve\Steam')){try{$sp=(Get-ItemProperty $rk -EA Stop); $s=if($sp.SteamPath){$sp.SteamPath}else{$sp.InstallPath}; if($s){$s=$s -replace '/','\'; $c+=(Join-Path $s 'steamapps\common\assettocorsa'); $v=Join-Path $s 'steamapps\libraryfolders.vdf'; if(Test-Path $v){$q=[char]34; $pat=$q+'path'+$q+'\s+'+$q+'([^'+$q+']+)'+$q; foreach($m in [regex]::Matches((Get-Content $v -Raw),$pat)){$c+=(Join-Path ($m.Groups[1].Value -replace '\\\\','\') 'steamapps\common\assettocorsa')}}}}catch{}}; $c+=@('C:\Program Files (x86)\Steam\steamapps\common\assettocorsa','C:\Program Files\Steam\steamapps\common\assettocorsa'); foreach($d in @('D','E','F','G','H')){$c+=($d+':\SteamLibrary\steamapps\common\assettocorsa'); $c+=($d+':\Steam\steamapps\common\assettocorsa')}; foreach($p in $c){if($p -and (Test-Path (Join-Path $p 'acs.exe'))){Write-Output $p; break}}" ^<nul 2^>nul`) do (
  if "%AC_DIR%"=="" (
    set "AC_DIR=%%D"
    set "AC_SOURCE=Steam"
  )
)
call :NormalizeAcDir
goto :eof
