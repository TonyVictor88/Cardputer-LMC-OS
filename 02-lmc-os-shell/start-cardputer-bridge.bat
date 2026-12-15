@echo off
setlocal
cd /d "%~dp0"
set PORT=%1
if "%PORT%"=="" set PORT=COM9
echo [LMC-OS] Starting Cardputer telemetry bridge on %PORT% + UDP:19888 + OTA:19889...
python -u "%~dp0host-feeder\cardputer_bridge.py" --port %PORT%
if errorlevel 1 (
  echo [LMC-OS] Bridge exited with error.
  pause
)
