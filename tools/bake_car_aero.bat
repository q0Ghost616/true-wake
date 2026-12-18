@echo off
if "%~1"=="" (
  echo Usage: bake_car_aero.bat ^<car_folder_name^|--all^> [AC_DIR]
  echo Examples:
  echo   bake_car_aero.bat rss_formula_hybrid_2020
  echo   bake_car_aero.bat --all "C:\Program Files (x86)\Steam\steamapps\common\assettocorsa"
  exit /b 1
)
set "ARG1=%~1"
set "AC_ARG="
if not "%~2"=="" set "AC_ARG=--ac-dir "%~2""
if /i "%ARG1%"=="--all" (
  python "%~dp0bake_car_aero.py" --all %AC_ARG%
) else (
  python "%~dp0bake_car_aero.py" --car "%ARG1%" %AC_ARG%
)
pause
