@echo off
title TrueWake 3D Wake Map Viewer
python "%~dp0tools\wake_3d_viewer.py" %*
if errorlevel 1 (
    echo.
    echo Ensure Python 3 is installed and you have recorded CSV telemetry in TrueWake.
    pause
)
