@echo off
setlocal
cd /d "%~dp0"
echo [LMC-OS] Starting Cardputer Virtual Mic Receiver (UDP:19890 -> VB-Audio CABLE Input)...
echo [LMC-OS] In Windows/Apps, select "CABLE Output (VB-Audio Virtual Cable)" as your Microphone.
python -u "%~dp0host-feeder\cardputer_mic.py" --port 19890 --gain 5.0
if errorlevel 1 (
  echo [LMC-OS] Mic receiver exited with error.
  pause
)
