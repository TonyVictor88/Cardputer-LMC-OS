# Cardputer LMC-OS & Wireless PC Mic

M5Stack Cardputer-Adv firmware (`02-lmc-os-shell`) + PC host tools:

- **LMC-OS Shell (`02-lmc-os-shell`)**: VFD phosphor industrial UI, USB/Wi-Fi telemetry monitor, SD-card app/update support, and **`07 PC MIC`** wireless microphone mode.
- **CardputerMic (`host-feeder/cardputer_mic.py` / `CardputerMic.exe`)**: Low-latency UDP:19890 receiver feeding VB-Audio Virtual Cable (`CABLE Input`) with PC-side DSP:
  - 50%-OLA Wiener spectral noise reduction + 80Hz high-pass filter
  - Adaptive noise floor tracking (`RECAL NOISE`)
  - Smooth noise gate with hangover
  - Bounded `waveOut` jitter buffer (`32ms` / `64ms` / `128ms` latency modes)
  - Cardputer VFD industrial dark GUI
- **Prebuilt Binaries**:
  - Windows standalone receiver: `02-lmc-os-shell/release/CardputerMic.exe` (also attached in GitHub Releases)
  - Cardputer SD firmware: `_firmware-sd-bin/LMC-OS-Cardputer-Adv.bin`
