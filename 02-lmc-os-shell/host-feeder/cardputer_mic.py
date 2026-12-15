"""Cardputer-Adv Wireless PC Microphone Receiver & DSP Processor.

Receives raw 16kHz 16-bit mono PCM over UDP:19890 ("MIC1" frames) from Cardputer-Adv,
applies PC-side DSP (80Hz high-pass, 50%-OLA Wiener spectral denoise, smooth noise gate,
gain + tanh soft-limiter), manages bounded low-latency waveOut buffering, and feeds
VB-Audio Virtual Cable ("CABLE Input").
"""
import argparse
import collections
import ctypes
import ctypes.wintypes as w
import math
import socket
import struct
import threading
import time

import numpy as np

winmm = ctypes.windll.winmm
CALLBACK_NULL = 0x00000000
WHDR_DONE = 0x00000001

LATENCY_PRESETS = {
    "low": (1, 2, "极低 32ms"),
    "balanced": (2, 4, "均衡 64ms"),
    "stable": (4, 7, "抗抖动 128ms"),
}


class WAVEOUTCAPSW(ctypes.Structure):
    _fields_ = [
        ("wMid", w.WORD),
        ("wPid", w.WORD),
        ("vDriverVersion", w.UINT),
        ("szPname", w.WCHAR * 32),
        ("dwFormats", w.DWORD),
        ("wChannels", w.WORD),
        ("wReserved1", w.WORD),
        ("dwSupport", w.DWORD),
    ]


class WAVEFORMATEX(ctypes.Structure):
    _fields_ = [
        ("wFormatTag", w.WORD),
        ("nChannels", w.WORD),
        ("nSamplesPerSec", w.DWORD),
        ("nAvgBytesPerSec", w.DWORD),
        ("nBlockAlign", w.WORD),
        ("wBitsPerSample", w.WORD),
        ("cbSize", w.WORD),
    ]


class WAVEHDR(ctypes.Structure):
    _fields_ = [
        ("lpData", ctypes.c_char_p),
        ("dwBufferLength", w.DWORD),
        ("dwBytesRecorded", w.DWORD),
        ("dwUser", ctypes.POINTER(ctypes.c_ulong)),
        ("dwFlags", w.DWORD),
        ("dwLoops", w.DWORD),
        ("lpNext", ctypes.c_void_p),
        ("reserved", ctypes.c_void_p),
    ]


def find_vbcable_device():
    n = winmm.waveOutGetNumDevs()
    for i in range(n):
        c = WAVEOUTCAPSW()
        if winmm.waveOutGetDevCapsW(i, ctypes.byref(c), ctypes.sizeof(c)) == 0:
            if "CABLE Input" in c.szPname:
                return i, c.szPname
    return None, None


class AudioState:
    """Thread-safe shared parameters and live telemetry between DSP thread and UI."""

    def __init__(self, gain=5.0, denoise=0.75, gate_db=-45.0, latency_mode="low", muted=False):
        self.lock = threading.Lock()
        self.gain = float(gain)
        self.denoise = float(denoise)
        self.gate_db = float(gate_db)
        self.latency_mode = latency_mode if latency_mode in LATENCY_PRESETS else "low"
        self.muted = bool(muted)
        self.recalibrate = True

        self.running = True
        self.connected = False
        self.peer_ip = ""
        self.dev_name = ""
        self.pkt_rate = 0.0
        self.latency_ms = 0.0
        self.in_db = -90.0
        self.out_db = -90.0
        self.gate_open = False
        self.dropped_pkts = 0
        self.error_msg = ""


class DspProcessor:
    """50%-Overlap-Add Wiener spectral denoiser + 80Hz HPF + smooth noise gate."""

    WIN_LEN = 512
    HOP = 256

    def __init__(self):
        # Periodic sqrt-Hann window for perfect 50%-OLA reconstruction
        n = np.arange(self.WIN_LEN, dtype=np.float64)
        self.win = np.sqrt(0.5 * (1.0 - np.cos(2.0 * np.pi * n / self.WIN_LEN)))
        self.in_buf = np.zeros(self.WIN_LEN, dtype=np.float64)
        self.ola_buf = np.zeros(self.WIN_LEN, dtype=np.float64)

        n_bins = self.WIN_LEN // 2 + 1
        self.noise_psd = np.full(n_bins, 1e4, dtype=np.float64)
        self.gain_smooth = np.ones(n_bins, dtype=np.float64)
        self.calib_left = 12  # ~192ms initial noise floor capture
        self.gate_env = 0.0
        self.hangover = 0

    def reset_noise(self):
        self.calib_left = 12
        self.gain_smooth.fill(0.1)

    def _process_hop(self, hop_samples, denoise_strength):
        # Shift analysis buffer and append 256 new samples
        self.in_buf[:self.HOP] = self.in_buf[self.HOP:]
        self.in_buf[self.HOP:] = hop_samples

        frame = self.in_buf * self.win
        spec = np.fft.rfft(frame)

        # 80Hz high-pass in frequency domain (bin width = 16000/512 = 31.25 Hz)
        spec[0] = 0.0
        spec[1] = 0.0
        spec[2] *= 0.35

        if denoise_strength > 0.01:
            mag2 = (spec.real * spec.real) + (spec.imag * spec.imag)
            if self.calib_left > 0:
                if self.calib_left == 12:
                    self.noise_psd = mag2.copy()
                else:
                    self.noise_psd = 0.75 * self.noise_psd + 0.25 * mag2
                self.calib_left -= 1
            else:
                total_e = float(np.sum(mag2[3:]))
                noise_e = float(np.sum(self.noise_psd[3:])) + 1e-9
                if total_e / noise_e < 2.2:
                    self.noise_psd = 0.92 * self.noise_psd + 0.08 * mag2
                else:
                    # Slow downward tracking so room noise drops are still learned
                    self.noise_psd = np.minimum(self.noise_psd, 0.996 * self.noise_psd + 0.004 * mag2)

            alpha = 1.0 + 2.6 * denoise_strength
            floor = 0.14 * (1.0 - 0.85 * denoise_strength)
            g_inst = np.maximum(floor, 1.0 - alpha * (self.noise_psd / (mag2 + 1e-9)))
            # Temporal + 3-bin spectral smoothing prevents watery musical noise
            self.gain_smooth = 0.55 * self.gain_smooth + 0.45 * g_inst
            g_pad = np.pad(self.gain_smooth, (1, 1), mode="edge")
            g_filt = 0.25 * g_pad[:-2] + 0.50 * g_pad[1:-1] + 0.25 * g_pad[2:]
            spec *= g_filt

        recon = np.fft.irfft(spec, n=self.WIN_LEN) * self.win
        self.ola_buf += recon
        out_hop = self.ola_buf[:self.HOP].copy()
        self.ola_buf[:self.HOP] = self.ola_buf[self.HOP:]
        self.ola_buf[self.HOP:] = 0.0
        return out_hop

    def process_frame(self, pcm_i16, gain, denoise_strength, gate_db, muted, recalibrate):
        if recalibrate:
            self.reset_noise()

        x = pcm_i16.astype(np.float64)
        in_rms = float(np.sqrt(np.mean(x * x)) + 1e-9)
        in_db = 20.0 * math.log10(in_rms / 32768.0)

        if muted:
            return np.zeros_like(pcm_i16), in_db, -90.0, False

        # Process in 256-sample hops (16ms) for 50% OLA continuity
        chunks = []
        for off in range(0, len(x), self.HOP):
            hop = x[off:off + self.HOP]
            if len(hop) < self.HOP:
                hop = np.pad(hop, (0, self.HOP - len(hop)))
            chunks.append(self._process_hop(hop, denoise_strength)[:len(x) - off])
        y = np.concatenate(chunks)[:len(x)]

        # Apply gain first, then evaluate noise gate on boosted clean signal
        y *= gain
        clean_rms = float(np.sqrt(np.mean(y * y)) + 1e-9)
        clean_db = 20.0 * math.log10(clean_rms / 32768.0)

        gate_open = True
        if gate_db > -64.5:
            if clean_db >= gate_db:
                self.hangover = 6  # ~192ms hangover
                self.gate_env = min(1.0, self.gate_env + 0.65)
            elif self.hangover > 0:
                self.hangover -= 1
                self.gate_env = min(1.0, self.gate_env + 0.35)
            else:
                gate_open = False
                self.gate_env = max(0.0, self.gate_env * 0.72 - 0.02)
            y *= self.gate_env
        else:
            self.gate_env = 1.0

        # Smooth tanh soft-limiter above 24000
        peak_mask = np.abs(y) > 24000.0
        if np.any(peak_mask):
            y[peak_mask] = 32767.0 * np.tanh(y[peak_mask] / 32767.0)

        out_i16 = np.clip(y, -32768.0, 32767.0).astype(np.int16)
        out_rms = float(np.sqrt(np.mean(y * y)) + 1e-9)
        out_db = 20.0 * math.log10(out_rms / 32768.0)
        return out_i16, in_db, out_db, gate_open


def audio_worker(state: AudioState, port: int, dev_id: int, cli_log: bool = False):
    winmm.timeBeginPeriod(1)
    if dev_id < 0:
        dev_id, dev_name = find_vbcable_device()
        if dev_id is None:
            with state.lock:
                state.error_msg = "未找到 'CABLE Input (VB-Audio Virtual Cable)'"
                state.running = False
            winmm.timeEndPeriod(1)
            return
    else:
        dev_name = f"Device #{dev_id}"

    with state.lock:
        state.dev_name = dev_name

    fmt = WAVEFORMATEX()
    fmt.wFormatTag = 1
    fmt.nChannels = 1
    fmt.nSamplesPerSec = 16000
    fmt.wBitsPerSample = 16
    fmt.nBlockAlign = 2
    fmt.nAvgBytesPerSec = 32000
    fmt.cbSize = 0

    hwo = w.HANDLE()
    rc = winmm.waveOutOpen(ctypes.byref(hwo), dev_id, ctypes.byref(fmt), 0, 0, CALLBACK_NULL)
    if rc != 0:
        with state.lock:
            state.error_msg = f"waveOutOpen 失败 (rc={rc})"
            state.running = False
        winmm.timeEndPeriod(1)
        return

    MAX_FRAME = 1024
    POOL = 24
    hdrs = []
    bufs = []
    for _ in range(POOL):
        b = ctypes.create_string_buffer(MAX_FRAME)
        h = WAVEHDR()
        h.lpData = ctypes.cast(b, ctypes.c_char_p)
        h.dwBufferLength = MAX_FRAME
        h.dwFlags = 0
        winmm.waveOutPrepareHeader(hwo, ctypes.byref(h), ctypes.sizeof(h))
        h.dwFlags |= WHDR_DONE
        hdrs.append(h)
        bufs.append(b)

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(0.2)

    if cli_log:
        print(f"[cardputer-mic] listening UDP:{port} -> dev#{dev_id} '{dev_name}'")

    dsp = DspProcessor()
    idx = 0
    pkts = 0
    last_log = time.time()
    last_rx = 0.0
    jitter = collections.deque()
    primed = False

    def count_inflight():
        cnt = 0
        for h in hdrs:
            if not (h.dwFlags & WHDR_DONE):
                cnt += 1
        return cnt

    def flush_frame(pcm_bytes):
        nonlocal idx, pkts
        flen = len(pcm_bytes)
        for _ in range(POOL):
            h = hdrs[idx]
            b = bufs[idx]
            idx = (idx + 1) % POOL
            if h.dwFlags & WHDR_DONE:
                ctypes.memmove(b, pcm_bytes, flen)
                h.dwBufferLength = flen
                winmm.waveOutWrite(hwo, ctypes.byref(h), ctypes.sizeof(h))
                pkts += 1
                return True
        return False

    try:
        while state.running:
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                if time.time() - last_rx > 1.2:
                    primed = False
                    jitter.clear()
                    with state.lock:
                        state.connected = False
                        state.pkt_rate = 0.0
                        state.in_db = -90.0
                        state.out_db = -90.0
                        state.latency_ms = 0.0
                continue

            if len(data) < 516 or data[:4] != b"MIC1":
                continue
            raw = data[4:]
            n_samp = len(raw) // 2
            if n_samp <= 0 or n_samp > 512:
                continue

            last_rx = time.time()
            with state.lock:
                gain = state.gain
                denoise = state.denoise
                gate_db = state.gate_db
                lat_mode = state.latency_mode
                muted = state.muted
                recal = state.recalibrate
                state.recalibrate = False

            prime_frames, max_inflight, _ = LATENCY_PRESETS[lat_mode]

            pcm_in = np.frombuffer(raw[:n_samp * 2], dtype="<i2")
            pcm_out, in_db, out_db, gate_open = dsp.process_frame(
                pcm_in, gain, denoise, gate_db, muted, recal
            )
            pcm_bytes = pcm_out.tobytes()

            jitter.append(pcm_bytes)
            if not primed:
                if len(jitter) >= prime_frames:
                    primed = True
                else:
                    continue

            # Enforce strict latency cap so Wi-Fi bursts never accumulate lag
            inflight = count_inflight()
            dropped = 0
            while len(jitter) + inflight > max_inflight and len(jitter) > 1:
                jitter.popleft()
                dropped += 1

            while jitter:
                if count_inflight() >= max_inflight:
                    jitter.popleft()
                    dropped += 1
                    continue
                flush_frame(jitter.popleft())

            frame_ms = (n_samp / 16000.0) * 1000.0
            cur_inflight = count_inflight()
            with state.lock:
                state.connected = True
                state.peer_ip = addr[0]
                state.in_db = in_db
                state.out_db = out_db
                state.gate_open = gate_open
                state.latency_ms = cur_inflight * frame_ms
                state.dropped_pkts += dropped

            now = time.time()
            if now - last_log >= 1.0:
                rate = pkts / (now - last_log)
                with state.lock:
                    state.pkt_rate = rate
                if cli_log:
                    print(
                        f"[cardputer-mic] {addr[0]} | {rate:.1f} pkt/s | "
                        f"lat={cur_inflight * frame_ms:.0f}ms | out={out_db:.1f}dB",
                        flush=True,
                    )
                pkts = 0
                last_log = now
    finally:
        winmm.waveOutReset(hwo)
        for h in hdrs:
            winmm.waveOutUnprepareHeader(hwo, ctypes.byref(h), ctypes.sizeof(h))
        winmm.waveOutClose(hwo)
        sock.close()
        winmm.timeEndPeriod(1)


def launch_gui(state: AudioState, port: int):
    import tkinter as tk

    BG = "#000000"
    CARD = "#050A0E"
    BORDER = "#164E63"
    ACCENT = "#00F0FF"
    ACCENT_DIM = "#083344"
    TEXT = "#CFFAFE"
    MUTED = "#5E8B99"
    WARN = "#F59E0B"
    ERR = "#FF3B5C"

    root = tk.Tk()
    root.title("LMC-OS // 07 PC MIC")
    root.geometry("472x448")
    root.resizable(False, False)
    root.configure(bg=BG)

    # Exact 24x24 Cardputer '07 PC MIC' icon for titlebar & taskbar
    icon_img = tk.PhotoImage(width=24, height=24)
    icon_img.put(BG, to=(0, 0, 24, 24))
    for rx, ry, rw, rh, col in (
        (9, 3, 6, 10, ACCENT),
        (11, 5, 2, 6, BG),
        (7, 10, 2, 4, ACCENT),
        (15, 10, 2, 4, ACCENT),
        (8, 14, 8, 2, ACCENT),
        (11, 16, 2, 3, ACCENT),
        (8, 19, 8, 2, ACCENT),
    ):
        icon_img.put(col, to=(rx, ry, rx + rw, ry + rh))
    icon_big = icon_img.zoom(2, 2)
    root.iconphoto(True, icon_big, icon_img)

    # Header (1px VFD bar)
    hdr = tk.Frame(root, bg=BG)
    hdr.pack(fill="x", padx=14, pady=(12, 6))
    tk.Label(hdr, text="// 07 PC MIC · HOST RX", fg=ACCENT, bg=BG, font=("Consolas", 12, "bold")).pack(side="left")
    lbl_status = tk.Label(hdr, text="[WAIT]", fg=WARN, bg=BG, font=("Consolas", 10, "bold"))
    lbl_status.pack(side="right")

    # Telemetry & Segmented VFD Meter Card
    card_stat = tk.Frame(root, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
    card_stat.pack(fill="x", padx=14, pady=5)

    lbl_dev = tk.Label(card_stat, text=f"OUT: INIT (UDP:{port})", fg=MUTED, bg=CARD, font=("Consolas", 9))
    lbl_dev.pack(anchor="w", padx=10, pady=(7, 2))

    lbl_metrics = tk.Label(
        card_stat,
        text="PKT: 0.0/s  LAT: 0ms  GATE: --  OUT: -90.0dB",
        fg=TEXT, bg=CARD, font=("Consolas", 9),
    )
    lbl_metrics.pack(anchor="w", padx=10, pady=(0, 6))

    meter_canvas = tk.Canvas(card_stat, height=18, bg=BG, highlightbackground=BORDER, highlightthickness=1)
    meter_canvas.pack(fill="x", padx=10, pady=(0, 9))

    # DSP Controls Card
    card_ctrl = tk.Frame(root, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
    card_ctrl.pack(fill="x", padx=14, pady=5)

    def add_slider(parent, title, frm, to, res, init_val, fmt_fn, on_change):
        row = tk.Frame(parent, bg=CARD)
        row.pack(fill="x", padx=10, pady=5)
        top = tk.Frame(row, bg=CARD)
        top.pack(fill="x")
        tk.Label(top, text=title, fg=TEXT, bg=CARD, font=("Consolas", 9, "bold")).pack(side="left")
        val_lbl = tk.Label(top, text=fmt_fn(init_val), fg=ACCENT, bg=CARD, font=("Consolas", 9, "bold"))
        val_lbl.pack(side="right")

        def _cb(v):
            fv = float(v)
            val_lbl.config(text=fmt_fn(fv))
            on_change(fv)

        sc = tk.Scale(
            row, from_=frm, to=to, resolution=res, orient="horizontal",
            showvalue=False, bg=CARD, fg=ACCENT, troughcolor=BG,
            highlightthickness=0, activebackground=ACCENT, sliderrelief="flat",
            bd=0, width=10, command=_cb,
        )
        sc.set(init_val)
        sc.pack(fill="x", pady=(2, 0))
        return sc

    def set_denoise(v):
        with state.lock:
            state.denoise = v / 100.0

    def set_gate(v):
        with state.lock:
            state.gate_db = v

    def set_gain(v):
        with state.lock:
            state.gain = v

    add_slider(card_ctrl, "DENOISE  [WIENER 50%-OLA]", 0, 100, 5, int(state.denoise * 100), lambda v: f"{int(v)}%", set_denoise)
    add_slider(card_ctrl, "NOISE GATE [THRESHOLD]", -65, -15, 1, state.gate_db, lambda v: "OFF" if v <= -64.5 else f"{int(v)} dB", set_gate)
    add_slider(card_ctrl, "MIC GAIN [SOFT-LIMIT]", 1.0, 10.0, 0.5, state.gain, lambda v: f"{v:.1f}x", set_gain)

    # Latency Mode Buttons (inverted VFD glow when selected)
    lat_row = tk.Frame(card_ctrl, bg=CARD)
    lat_row.pack(fill="x", padx=10, pady=(8, 10))
    tk.Label(lat_row, text="LATENCY", fg=TEXT, bg=CARD, font=("Consolas", 9, "bold")).pack(side="left")

    lat_btns = {}

    def select_latency(mode):
        with state.lock:
            state.latency_mode = mode
        for m, btn in lat_btns.items():
            if m == mode:
                btn.config(bg=ACCENT, fg=BG)
            else:
                btn.config(bg=ACCENT_DIM, fg=TEXT)

    for mode, short_lbl in (("stable", "128ms"), ("balanced", "64ms"), ("low", "32ms")):
        b = tk.Button(
            lat_row, text=short_lbl, relief="flat", font=("Consolas", 9, "bold"),
            padx=10, pady=2, bd=0, highlightthickness=1, highlightbackground=BORDER,
            command=lambda m=mode: select_latency(m),
        )
        b.pack(side="right", padx=3)
        lat_btns[mode] = b
    select_latency(state.latency_mode)

    # Action Buttons
    act_row = tk.Frame(root, bg=BG)
    act_row.pack(fill="x", padx=14, pady=(8, 10))

    def on_recal():
        with state.lock:
            state.recalibrate = True

    def on_mute():
        with state.lock:
            state.muted = not state.muted
            m = state.muted
        btn_mute.config(
            text="[UNMUTE]" if m else "[MUTE]",
            bg=ERR if m else ACCENT_DIM,
            fg=BG if m else TEXT,
        )

    tk.Button(
        act_row, text="[RECAL NOISE]", relief="flat", bg=ACCENT_DIM, fg=ACCENT,
        font=("Consolas", 9, "bold"), padx=12, pady=5, bd=0,
        highlightthickness=1, highlightbackground=BORDER, command=on_recal,
    ).pack(side="left")

    btn_mute = tk.Button(
        act_row, text="[MUTE]", relief="flat", bg=ACCENT_DIM, fg=TEXT,
        font=("Consolas", 9, "bold"), padx=14, pady=5, bd=0,
        highlightthickness=1, highlightbackground=BORDER, command=on_mute,
    )
    btn_mute.pack(side="right")

    def tick():
        with state.lock:
            err = state.error_msg
            conn = state.connected
            ip = state.peer_ip
            dev = state.dev_name
            rate = state.pkt_rate
            lat = state.latency_ms
            out_db = state.out_db
            gate_open = state.gate_open
            muted = state.muted
            running = state.running

        if err:
            lbl_status.config(text=f"[ERR: {err}]", fg=ERR)
        elif muted:
            lbl_status.config(text="[MUTED]", fg=ERR)
        elif conn:
            lbl_status.config(text=f"[LINK {ip}]", fg=ACCENT)
        else:
            lbl_status.config(text=f"[WAIT UDP:{port}]", fg=WARN)

        if dev:
            lbl_dev.config(text=f"OUT: {dev}")

        gate_txt = "OPEN" if gate_open else "SHUT"
        lbl_metrics.config(
            text=f"PKT:{rate:4.1f}/s  LAT:{lat:2.0f}ms  GATE:{gate_txt}  {out_db:5.1f}dB"
        )

        # 24-segment VFD bar meter matching Cardputer UI
        meter_canvas.delete("all")
        w_px = max(240, meter_canvas.winfo_width())
        segs = 24
        gap = 2
        seg_w = max(4, (w_px - (segs + 1) * gap) // segs)
        frac = 0.0 if muted else max(0.0, min(1.0, (out_db + 65.0) / 65.0))
        lit = int(round(frac * segs))
        for i in range(segs):
            x0 = gap + i * (seg_w + gap)
            x1 = x0 + seg_w
            if i < lit:
                col = ERR if i >= 21 else (WARN if i >= 17 else ACCENT)
            else:
                col = "#0A1B22"
            meter_canvas.create_rectangle(x0, 3, x1, 15, fill=col, width=0)

        if running:
            root.after(50, tick)

    def on_close():
        state.running = False
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    root.after(50, tick)
    root.mainloop()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=19890)
    ap.add_argument("--device", type=int, default=-1)
    ap.add_argument("--gain", type=float, default=5.0)
    ap.add_argument("--denoise", type=float, default=0.75, help="0.0..1.0 Wiener spectral denoise strength")
    ap.add_argument("--gate", type=float, default=-45.0, help="Noise gate threshold in dBFS (-65 disables)")
    ap.add_argument("--latency", choices=["low", "balanced", "stable"], default="low")
    ap.add_argument("--no-gui", action="store_true")
    args = ap.parse_args()

    state = AudioState(
        gain=args.gain,
        denoise=args.denoise,
        gate_db=args.gate,
        latency_mode=args.latency,
    )

    t = threading.Thread(
        target=audio_worker,
        args=(state, args.port, args.device, args.no_gui),
        daemon=True,
    )
    t.start()

    if args.no_gui:
        try:
            while state.running:
                time.sleep(0.25)
        except KeyboardInterrupt:
            state.running = False
    else:
        launch_gui(state, args.port)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
