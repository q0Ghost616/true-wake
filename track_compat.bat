@echo off
setlocal EnableExtensions

powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0track_compat.ps1" %*
set "EXIT_CODE=%ERRORLEVEL%"

if "%~1"=="" if not "%EXIT_CODE%"=="0" pause
exit /b %EXIT_CODE%
