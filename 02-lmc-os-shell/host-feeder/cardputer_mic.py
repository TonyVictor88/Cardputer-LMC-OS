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
import os
import socket
import struct
import sys
import threading
import time

import numpy as np
import onnxruntime as ort
import pyaudiowpatch as pyaudio
import soxr
from pyrnnoise import RNNoise

ALGO_LABELS = {
    "gtcrn": "GTCRN",
    "rnnoise": "RNNoise",
    "wiener": "WIENER",
    "raw": "RAW",
}


def resolve_resource(rel_path):
    base = getattr(sys, "_MEIPASS", os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, rel_path)

winmm = ctypes.windll.winmm
CALLBACK_NULL = 0x00000000
WHDR_DONE = 0x00000001

LATENCY_PRESETS = {
    "ultra": (2, 6, "极低 20ms"),
    "low": (3, 8, "低延迟 30ms"),
    "balanced": (5, 12, "均衡 50ms"),
    "smooth": (10, 18, "平滑 100ms"),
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

    def __init__(self, gain=5.0, denoise=0.90, gate_db=-42.0, latency_mode="balanced", muted=False, agc_max=3.0, algo="gtcrn", aec=True):
        self.lock = threading.Lock()
        self.gain = float(gain)
        self.denoise = float(denoise)
        self.gate_db = float(gate_db)
        self.latency_mode = latency_mode if latency_mode in LATENCY_PRESETS else "balanced"
        self.muted = bool(muted)
        self.agc_max = float(agc_max)
        self.algo = algo if algo in ALGO_LABELS else "gtcrn"
        self.aec = bool(aec)
        self.monitor = False
        self.target_rate = 24000
        self.actual_rate = 24000
        self.pending_rate_cmd = False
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


class WasapiLoopbackRef:
    """Non-blocking Windows WASAPI loopback capture resampled to 16kHz mono for AEC."""

    def __init__(self):
        self.lock = threading.Lock()
        self.ring = np.zeros(0, dtype=np.float32)
        self.last_cb = 0.0
        self.pa = None
        self.stream = None
        self.available = False
        self.dev_name = ""

    def start(self):
        try:
            self.pa = pyaudio.PyAudio()
            wasapi = self.pa.get_host_api_info_by_type(pyaudio.paWASAPI)
            spk = self.pa.get_device_info_by_index(wasapi["defaultOutputDevice"])
            lb = None
            for d in self.pa.get_loopback_device_info_generator():
                if spk["name"] in d["name"]:
                    lb = d
                    break
            if lb is None:
                self.stop()
                return
            rate = int(lb["defaultSampleRate"])
            ch = max(1, int(lb["maxInputChannels"]))
            self.dev_name = lb["name"]
            rs = soxr.ResampleStream(rate, 24000, 1, dtype="float32", quality="LQ")

            def _cb(in_data, _fc, _ti, _status):
                arr = np.frombuffer(in_data, dtype=np.int16).reshape(-1, ch).mean(axis=1).astype(np.float32)
                y = rs.resample_chunk(arr, last=False)
                if len(y) > 0:
                    with self.lock:
                        self.ring = np.concatenate((self.ring, y))
                        if len(self.ring) > 8000:
                            self.ring = self.ring[-8000:]
                        self.last_cb = time.time()
                return (None, pyaudio.paContinue)

            self.stream = self.pa.open(
                format=pyaudio.paInt16,
                channels=ch,
                rate=rate,
                input=True,
                input_device_index=lb["index"],
                frames_per_buffer=max(128, int(rate * 0.016)),
                stream_callback=_cb,
            )
            self.stream.start_stream()
            self.available = True
        except Exception:
            self.stop()

    def pop_samples(self, n):
        with self.lock:
            if not self.available or (time.time() - self.last_cb > 0.25) or len(self.ring) == 0:
                return np.zeros(n, dtype=np.float64)
            take = min(n, len(self.ring))
            out = self.ring[:take].astype(np.float64)
            self.ring = self.ring[take:]
        if take < n:
            out = np.pad(out, (0, n - take))
        return out

    def stop(self):
        self.available = False
        try:
            if self.stream is not None:
                self.stream.stop_stream()
                self.stream.close()
        except Exception:
            pass
        self.stream = None
        try:
            if self.pa is not None:
                self.pa.terminate()
        except Exception:
            pass
        self.pa = None


class AecProcessor:
    """256ms Partitioned-Block Frequency-Domain NLMS Echo Canceller @ 24kHz."""

    WIN_LEN = 768
    HOP = 384
    BLOCKS = 16  # 16 * 16ms = 256ms tail covers speaker->air->Cardputer->WiFi delay

    def __init__(self):
        n = np.arange(self.WIN_LEN, dtype=np.float64)
        self.win = np.sqrt(0.5 * (1.0 - np.cos(2.0 * np.pi * n / self.WIN_LEN)))
        self.mic_buf = np.zeros(self.WIN_LEN, dtype=np.float64)
        self.ref_buf = np.zeros(self.WIN_LEN, dtype=np.float64)
        self.ola_buf = np.zeros(self.WIN_LEN, dtype=np.float64)
        n_bins = self.WIN_LEN // 2 + 1
        self.x_hist = np.zeros((self.BLOCKS, n_bins), dtype=np.complex128)
        self.w = np.zeros((self.BLOCKS, n_bins), dtype=np.complex128)

    def reset(self):
        self.mic_buf.fill(0.0)
        self.ref_buf.fill(0.0)
        self.ola_buf.fill(0.0)
        self.x_hist.fill(0.0)
        self.w.fill(0.0)

    def process_hop(self, mic_hop, ref_hop):
        self.mic_buf[:self.HOP] = self.mic_buf[self.HOP:]
        self.mic_buf[self.HOP:] = mic_hop / 32768.0
        self.ref_buf[:self.HOP] = self.ref_buf[self.HOP:]
        self.ref_buf[self.HOP:] = ref_hop / 32768.0

        Y = np.fft.rfft(self.mic_buf * self.win)
        X = np.fft.rfft(self.ref_buf * self.win)

        self.x_hist[1:] = self.x_hist[:-1]
        self.x_hist[0] = X

        ref_energy = float(np.mean(np.abs(self.x_hist) ** 2))
        if ref_energy > 1e-6:
            E_hat = np.sum(self.w * self.x_hist, axis=0)
            E = Y - E_hat

            P_x = np.sum(np.abs(self.x_hist) ** 2, axis=0) + 1e-4
            y_e = float(np.sum(np.abs(Y) ** 2)) + 1e-8
            e_e = float(np.sum(np.abs(E) ** 2)) + 1e-8
            # Double-talk protection: slow adaptation when near-end speech dominates
            dt_ratio = e_e / (y_e + 1e-8)
            mu = 0.26 if dt_ratio < 1.5 else 0.04
            self.w += mu * np.conj(self.x_hist) * (E[None, :] / P_x[None, :])
            # Gentle leakage prevents weight drift
            self.w *= 0.998

            # Soft residual echo post-filter + strict energy clamp:
            # AEC may only attenuate mic signal Y, never inject phantom far-end audio when mic is silent
            echo_p = np.abs(E_hat) ** 2
            err_p = np.abs(E) ** 2 + 1e-8
            g_res = np.maximum(0.18, 1.0 - 0.80 * (echo_p / (err_p + echo_p)))
            E *= g_res
            y_mag = np.abs(Y)
            e_mag = np.abs(E) + 1e-12
            over = e_mag > y_mag
            if np.any(over):
                E[over] *= (y_mag[over] / e_mag[over])
            recon = np.fft.irfft(E, n=self.WIN_LEN) * self.win
            self.ola_buf += recon
            out_hop = self.ola_buf[:self.HOP].copy()
            self.ola_buf[:self.HOP] = self.ola_buf[self.HOP:]
            self.ola_buf[self.HOP:] = 0.0
            return out_hop * 32768.0
        else:
            # No speaker audio playing: bypass OLA reconstruction for zero coloration
            self.ola_buf.fill(0.0)
            return mic_hop


class DspProcessor:
    """Multi-engine PC DSP chain @ 24kHz: GTCRN / RNNoise / Wiener 24kHz / Raw 24kHz."""

    WIN_16 = 512
    HOP_16 = 256
    WIN_24 = 768
    HOP_24 = 384

    def __init__(self):
        self.rn = RNNoise(sample_rate=16000)
        self.hp_prev_x = 0.0
        self.hp_prev_y = 0.0
        self.dry_tail = np.zeros(320, dtype=np.float64)
        self.aec_mic_tail = np.zeros(0, dtype=np.float64)
        self.aec_ref_tail = np.zeros(0, dtype=np.float64)
        self.gtcrn_tail = np.zeros(0, dtype=np.float32)
        self.gtcrn_dry_tail = np.zeros(self.HOP_16, dtype=np.float32)
        self.wiener_tail = np.zeros(0, dtype=np.float64)
        self.gate_env = 0.0
        self.hangover = 0
        self.last_vad = 0.0
        self.agc_gain = 1.0
        self.prev_y16_end = 0.0
        self.active_algo = "gtcrn"
        self.aec = AecProcessor()

        self.rs_16_in = soxr.ResampleStream(16000, 24000, 1, dtype="float32", quality="LQ")
        self.rs_24_to_16 = soxr.ResampleStream(24000, 16000, 1, dtype="float32", quality="LQ")
        self.rs_16_to_24 = soxr.ResampleStream(16000, 24000, 1, dtype="float32", quality="LQ")

        # 50%-OLA sqrt-Hann windows for 16kHz GTCRN & 24kHz Wiener
        n16 = np.arange(self.WIN_16, dtype=np.float32)
        self.win16 = np.sqrt(0.5 * (1.0 - np.cos(2.0 * np.pi * n16 / self.WIN_16)))
        self.in_buf16 = np.zeros(self.WIN_16, dtype=np.float32)
        self.ola_buf16 = np.zeros(self.WIN_16, dtype=np.float32)

        n24 = np.arange(self.WIN_24, dtype=np.float32)
        self.win24 = np.sqrt(0.5 * (1.0 - np.cos(2.0 * np.pi * n24 / self.WIN_24)))
        self.in_buf24 = np.zeros(self.WIN_24, dtype=np.float32)
        self.ola_buf24 = np.zeros(self.WIN_24, dtype=np.float32)

        # GTCRN ONNX session
        gtcrn_path = resolve_resource(os.path.join("models", "gtcrn_simple.onnx"))
        self.gtcrn_sess = None
        if os.path.exists(gtcrn_path):
            opts = ort.SessionOptions()
            opts.intra_op_num_threads = 1
            opts.inter_op_num_threads = 1
            self.gtcrn_sess = ort.InferenceSession(gtcrn_path, sess_options=opts, providers=["CPUExecutionProvider"])
        self.g_conv = np.zeros((2, 1, 16, 16, 33), dtype=np.float32)
        self.g_tra = np.zeros((2, 3, 1, 1, 16), dtype=np.float32)
        self.g_inter = np.zeros((2, 1, 33, 16), dtype=np.float32)

        # Wiener 24kHz spectral state
        n_bins24 = self.WIN_24 // 2 + 1
        self.w_noise = np.full(n_bins24, 1e4, dtype=np.float64)
        self.w_gain = np.ones(n_bins24, dtype=np.float64)
        self.w_calib = 12

    def reset_noise(self):
        self.rn = RNNoise(sample_rate=16000)
        self.dry_tail = np.zeros(320, dtype=np.float64)
        self.aec_mic_tail = np.zeros(0, dtype=np.float64)
        self.aec_ref_tail = np.zeros(0, dtype=np.float64)
        self.gtcrn_tail = np.zeros(0, dtype=np.float32)
        self.gtcrn_dry_tail = np.zeros(self.HOP_16, dtype=np.float32)
        self.wiener_tail = np.zeros(0, dtype=np.float64)
        self.in_buf16.fill(0.0)
        self.ola_buf16.fill(0.0)
        self.in_buf24.fill(0.0)
        self.ola_buf24.fill(0.0)
        self.g_conv.fill(0.0)
        self.g_tra.fill(0.0)
        self.g_inter.fill(0.0)
        self.w_calib = 12
        self.w_gain.fill(0.2)
        self.aec.reset()
        self.rs_24_to_16 = soxr.ResampleStream(24000, 16000, 1, dtype="float32", quality="LQ")
        self.rs_16_to_24 = soxr.ResampleStream(16000, 24000, 1, dtype="float32", quality="LQ")

    def _hpf_80hz(self, x_f64):
        out = np.empty_like(x_f64)
        px = self.hp_prev_x
        py = self.hp_prev_y
        a = 0.979  # 80Hz @ 24kHz
        for i in range(len(x_f64)):
            xi = x_f64[i]
            yi = a * (py + xi - px)
            px = xi
            py = yi
            out[i] = yi
        self.hp_prev_x = px
        self.hp_prev_y = py
        return out

    def _run_gtcrn_hop(self, hop_f32):
        self.in_buf16[:self.HOP_16] = self.in_buf16[self.HOP_16:]
        self.in_buf16[self.HOP_16:] = hop_f32 / 32768.0
        if self.gtcrn_sess is None:
            return hop_f32.astype(np.float64)
        spec = np.fft.rfft(self.in_buf16 * self.win16)
        mix = np.stack([spec.real, spec.imag], axis=-1)[None, :, None, :].astype(np.float32)
        enh, self.g_conv, self.g_tra, self.g_inter = self.gtcrn_sess.run(
            None,
            {"mix": mix, "conv_cache": self.g_conv, "tra_cache": self.g_tra, "inter_cache": self.g_inter},
        )
        ec = enh[0, :, 0, 0] + 1j * enh[0, :, 0, 1]
        recon = np.fft.irfft(ec, n=self.WIN_16).astype(np.float32) * self.win16
        self.ola_buf16 += recon
        out_hop = self.ola_buf16[:self.HOP_16].copy()
        self.ola_buf16[:self.HOP_16] = self.ola_buf16[self.HOP_16:]
        self.ola_buf16[self.HOP_16:] = 0.0
        return out_hop.astype(np.float64) * 32768.0

    def _run_wiener_hop(self, hop_f64, strength):
        self.in_buf24[:self.HOP_24] = self.in_buf24[self.HOP_24:]
        self.in_buf24[self.HOP_24:] = hop_f64.astype(np.float32)
        spec = np.fft.rfft(self.in_buf24.astype(np.float64) * self.win24)
        if strength > 0.01:
            mag2 = (spec.real * spec.real) + (spec.imag * spec.imag)
            if self.w_calib > 0:
                self.w_noise = mag2.copy() if self.w_calib == 12 else (0.75 * self.w_noise + 0.25 * mag2)
                self.w_calib -= 1
            else:
                te = float(np.sum(mag2[4:]))
                ne = float(np.sum(self.w_noise[4:])) + 1e-9
                if te / ne < 2.2:
                    self.w_noise = 0.92 * self.w_noise + 0.08 * mag2
                else:
                    self.w_noise = np.minimum(self.w_noise, 0.996 * self.w_noise + 0.004 * mag2)
            alpha = 1.0 + 2.6 * strength
            floor = 0.14 * (1.0 - 0.85 * strength)
            gi = np.maximum(floor, 1.0 - alpha * (self.w_noise / (mag2 + 1e-9)))
            self.w_gain = 0.55 * self.w_gain + 0.45 * gi
            gp = np.pad(self.w_gain, (1, 1), mode="edge")
            gf = 0.25 * gp[:-2] + 0.50 * gp[1:-1] + 0.25 * gp[2:]
            spec *= gf
        recon = np.fft.irfft(spec, n=self.WIN_24) * self.win24
        self.ola_buf24 += recon.astype(np.float32)
        out_hop = self.ola_buf24[:self.HOP_24].copy()
        self.ola_buf24[:self.HOP_24] = self.ola_buf24[self.HOP_24:]
        self.ola_buf24[self.HOP_24:] = 0.0
        return out_hop.astype(np.float64)

    def process_frame(self, pcm_i16, in_sr, gain, denoise_strength, gate_db, muted, recalibrate, agc_max=3.0, algo="gtcrn", ref_f64=None, aec_enabled=True):
        if recalibrate or algo != self.active_algo:
            self.reset_noise()
            self.active_algo = algo

        if in_sr == 16000:
            n_in = len(pcm_i16)
            n24 = (n_in * 3) // 2
            x = np.interp(
                np.linspace(0.0, 1.0, n24, endpoint=False),
                np.linspace(0.0, 1.0, n_in, endpoint=False),
                pcm_i16.astype(np.float64),
            )
        else:
            x = pcm_i16.astype(np.float64)

        in_rms = float(np.sqrt(np.mean(x * x)) + 1e-9)
        in_db = 20.0 * math.log10(in_rms / 32768.0)

        x_hp = self._hpf_80hz(x)

        if aec_enabled and ref_f64 is not None and len(ref_f64) >= len(x_hp):
            self.aec_mic_tail = np.concatenate((self.aec_mic_tail, x_hp))
            self.aec_ref_tail = np.concatenate((self.aec_ref_tail, ref_f64[:len(x_hp)]))
            n_aec = (min(len(self.aec_mic_tail), len(self.aec_ref_tail)) // self.HOP_24) * self.HOP_24
            if n_aec == 0:
                return np.zeros(0, dtype=np.int16), in_db, -90.0, False
            aec_parts = []
            for off in range(0, n_aec, self.HOP_24):
                aec_parts.append(self.aec.process_hop(
                    self.aec_mic_tail[off:off + self.HOP_24],
                    self.aec_ref_tail[off:off + self.HOP_24],
                ))
            self.aec_mic_tail = self.aec_mic_tail[n_aec:]
            self.aec_ref_tail = self.aec_ref_tail[n_aec:]
            x_hp = np.concatenate(aec_parts)

        if algo in ("rnnoise", "gtcrn"):
            n24 = len(x_hp)
            n16 = (n24 * 2) // 3
            x16 = np.interp(
                np.linspace(0.0, 1.0, n16, endpoint=False),
                np.linspace(0.0, 1.0, n24, endpoint=False),
                x_hp,
            ).astype(np.float32)
            if algo == "rnnoise":
                x16_i16 = np.clip(x16, -32768.0, 32767.0).astype(np.int16)
                self.dry_tail = np.concatenate((self.dry_tail, x16.astype(np.float64)))
                wet_chunks = []
                vad_max = 0.0
                for prob, out_sub in self.rn.denoise_chunk(x16_i16, partial=False):
                    p = float(prob.flat[0])
                    if p > vad_max:
                        vad_max = p
                    wet_chunks.append(out_sub.reshape(-1).astype(np.float64))
                if not wet_chunks:
                    return np.zeros(0, dtype=np.int16), in_db, -90.0, False
                wet = np.concatenate(wet_chunks)
                n_out = len(wet)
                dry = self.dry_tail[:n_out]
                self.dry_tail = self.dry_tail[n_out:]
                self.last_vad = 0.4 * self.last_vad + 0.6 * vad_max
                dry_mix = (1.0 - denoise_strength) ** 2.5
                y16 = dry * dry_mix + wet * (1.0 - dry_mix)
                n24_out = (n_out * 3) // 2
            else:
                self.gtcrn_tail = np.concatenate((self.gtcrn_tail, x16))
                self.gtcrn_dry_tail = np.concatenate((self.gtcrn_dry_tail, x16))
                n_gt = (len(self.gtcrn_tail) // self.HOP_16) * self.HOP_16
                if n_gt == 0:
                    return np.zeros(0, dtype=np.int16), in_db, -90.0, False
                wet_parts = []
                for off in range(0, n_gt, self.HOP_16):
                    wet_parts.append(self._run_gtcrn_hop(self.gtcrn_tail[off:off + self.HOP_16]))
                self.gtcrn_tail = self.gtcrn_tail[n_gt:]
                dry16 = self.gtcrn_dry_tail[:n_gt].astype(np.float64)
                self.gtcrn_dry_tail = self.gtcrn_dry_tail[n_gt:]
                wet = np.concatenate(wet_parts)
                self.last_vad = 0.6
                dry_mix = (1.0 - denoise_strength) ** 2.5
                y16 = dry16 * dry_mix + wet * (1.0 - dry_mix)
                n24_out = (n_gt * 3) // 2
            xp = np.linspace(0.0, float(len(y16)), len(y16) + 1)
            yp = np.concatenate(([self.prev_y16_end], y16))
            self.prev_y16_end = float(y16[-1])
            y = np.interp(np.linspace(0.0, float(len(y16)), n24_out, endpoint=False), xp, yp)
        elif algo == "wiener":
            self.wiener_tail = np.concatenate((self.wiener_tail, x_hp))
            n_wi = (len(self.wiener_tail) // self.HOP_24) * self.HOP_24
            if n_wi == 0:
                return np.zeros(0, dtype=np.int16), in_db, -90.0, False
            wet_parts = []
            for off in range(0, n_wi, self.HOP_24):
                wet_parts.append(self._run_wiener_hop(self.wiener_tail[off:off + self.HOP_24], denoise_strength))
            self.wiener_tail = self.wiener_tail[n_wi:]
            y = np.concatenate(wet_parts)
            self.last_vad = 0.6
        else:  # "raw" 24kHz full-bandwidth
            y = x_hp.copy()
            self.last_vad = 0.6

        if muted:
            return np.zeros(len(y), dtype=np.int16), in_db, -90.0, False

        # Smooth AGC BEFORE manual gain (only boost actual speech >180 RMS, never quiet breath tails)
        if agc_max > 1.05 and self.last_vad >= 0.28:
            cur_rms = float(np.sqrt(np.mean(y * y)) + 1e-9)
            if cur_rms > 180.0:
                desired = min(agc_max, max(0.7, 2500.0 / cur_rms))
                rate = 0.16 if desired < self.agc_gain else 0.06
                self.agc_gain = (1.0 - rate) * self.agc_gain + rate * desired
        elif agc_max <= 1.05:
            self.agc_gain = 1.0
        y *= self.agc_gain
        y *= gain

        clean_rms = float(np.sqrt(np.mean(y * y)) + 1e-9)
        clean_db = 20.0 * math.log10(clean_rms / 32768.0)

        # Dual VAD + dB noise gate with per-sample smooth ramp (no 16ms staircase clicks)
        gate_open = True
        if gate_db > -64.5:
            prev_env = self.gate_env
            vad_ok = (self.last_vad >= 0.38) if (algo == "rnnoise" and denoise_strength >= 0.2) else True
            speech_detected = (clean_db >= gate_db) and vad_ok
            if speech_detected:
                self.hangover = 14  # ~224ms hold keeps natural word tail intact
                self.gate_env = min(1.0, self.gate_env + 0.85)
            elif self.hangover > 0:
                self.hangover -= 1
                self.gate_env = min(1.0, self.gate_env + 0.40)
            else:
                gate_open = False
                # Crisp 48ms (3-frame) fade avoids lingering robotic NN tail
                self.gate_env = max(0.0, self.gate_env - 0.34)
            if prev_env != self.gate_env:
                y *= np.linspace(prev_env, self.gate_env, len(y), dtype=np.float64)
            else:
                y *= self.gate_env
        else:
            self.gate_env = 1.0

        # Transparent soft-knee limiter above 24000 (keeps normal speech linear and natural)
        peak_mask = np.abs(y) > 24000.0
        if np.any(peak_mask):
            sign = np.sign(y[peak_mask])
            over = np.abs(y[peak_mask]) - 24000.0
            y[peak_mask] = sign * (24000.0 + 8767.0 * np.tanh(over / 8767.0))

        out_rms = float(np.sqrt(np.mean(y * y)) + 1e-9)
        out_db = 20.0 * math.log10(out_rms / 32768.0)

        # Native 16kHz output (lets Windows/VB-Cable sinc resampler avoid cubic aliasing)
        out_i16 = np.clip(y, -32768.0, 32767.0).astype(np.int16)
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
    fmt.nSamplesPerSec = 24000
    fmt.wBitsPerSample = 16
    fmt.nBlockAlign = 2
    fmt.nAvgBytesPerSec = 48000
    fmt.cbSize = 0

    hwo = w.HANDLE()
    rc = winmm.waveOutOpen(ctypes.byref(hwo), dev_id, ctypes.byref(fmt), 0, 0, CALLBACK_NULL)
    if rc != 0:
        with state.lock:
            state.error_msg = f"waveOutOpen 失败 (rc={rc})"
            state.running = False
        winmm.timeEndPeriod(1)
        return

    MAX_FRAME = 2048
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

    # Optional sidetone monitor output on Windows Default Speaker/Headphones (WAVE_MAPPER)
    hwo_mon = w.HANDLE()
    mon_hdrs, mon_bufs = [], []
    mon_idx = 0
    if winmm.waveOutOpen(ctypes.byref(hwo_mon), 0xFFFFFFFF, ctypes.byref(fmt), 0, 0, CALLBACK_NULL) == 0:
        for _ in range(POOL):
            mb = ctypes.create_string_buffer(MAX_FRAME)
            mh = WAVEHDR()
            mh.lpData = ctypes.cast(mb, ctypes.c_char_p)
            mh.dwBufferLength = MAX_FRAME
            mh.dwFlags = 0
            winmm.waveOutPrepareHeader(hwo_mon, ctypes.byref(mh), ctypes.sizeof(mh))
            mh.dwFlags |= WHDR_DONE
            mon_hdrs.append(mh)
            mon_bufs.append(mb)
    else:
        hwo_mon = None

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(0.2)

    if cli_log:
        print(f"[cardputer-mic] listening UDP:{port} -> dev#{dev_id} '{dev_name}'")

    dsp = DspProcessor()
    loopback = WasapiLoopbackRef()
    loopback.start()
    idx = 0
    pkts = 0
    last_log = time.time()
    last_rx = 0.0
    last_ack = 0.0
    ring_lock = threading.Lock()
    pcm_ring = bytearray()
    mon_ring = bytearray()
    primed = False
    mon_primed = False
    CHUNK_BYTES = 480  # fixed 10ms @ 24kHz (240 samples) steady-state waveOut frames

    def count_inflight():
        cnt = 0
        for h in hdrs:
            if not (h.dwFlags & WHDR_DONE):
                cnt += 1
        return cnt

    def count_mon_inflight():
        cnt = 0
        for mh in mon_hdrs:
            if not (mh.dwFlags & WHDR_DONE):
                cnt += 1
        return cnt

    mon_duck = 1.0
    was_mon_on = False

    def flush_mon_frame(pcm_bytes):
        nonlocal mon_idx, mon_duck
        if hwo_mon is None:
            return False
        mon_arr = np.frombuffer(pcm_bytes, dtype="<i2").astype(np.float32)
        if np.max(np.abs(mon_arr)) > 31000.0:
            mon_duck = max(0.15, mon_duck * 0.70)
        else:
            mon_duck = min(1.0, mon_duck + 0.025)
        mon_scaled = np.clip(mon_arr * mon_duck, -32768.0, 32767.0).astype("<i2").tobytes()
        for _ in range(POOL):
            mh = mon_hdrs[mon_idx]
            mb = mon_bufs[mon_idx]
            mon_idx = (mon_idx + 1) % POOL
            if mh.dwFlags & WHDR_DONE:
                ctypes.memmove(mb, mon_scaled, len(mon_scaled))
                mh.dwBufferLength = len(mon_scaled)
                winmm.waveOutWrite(hwo_mon, ctypes.byref(mh), ctypes.sizeof(mh))
                return True
        return False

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

    def player_loop():
        nonlocal primed, mon_primed, mon_duck, was_mon_on
        while state.running:
            with state.lock:
                lat_mode = state.latency_mode
                mon_on = state.monitor
            prime_frames, max_inflight, _ = LATENCY_PRESETS[lat_mode]
            prime_bytes = prime_frames * CHUNK_BYTES
            mon_prime_bytes = max(prime_bytes, 4 * CHUNK_BYTES)
            max_ring_bytes = max_inflight * CHUNK_BYTES

            if not mon_on and was_mon_on:
                if hwo_mon is not None:
                    winmm.waveOutReset(hwo_mon)
                mon_duck = 1.0
                mon_primed = False
                with ring_lock:
                    mon_ring.clear()
            elif mon_on and not was_mon_on:
                mon_primed = False
                with ring_lock:
                    mon_ring.clear()
            was_mon_on = mon_on

            with ring_lock:
                rlen = len(pcm_ring)
                if primed and rlen < CHUNK_BYTES and count_inflight() == 0:
                    primed = False
                if not primed:
                    if rlen >= prime_bytes:
                        primed = True
                    else:
                        rlen = 0
                if primed and rlen > max_ring_bytes:
                    excess = ((rlen - max_ring_bytes) // 2) * 2
                    if excess > 0:
                        del pcm_ring[:excess]
                        with state.lock:
                            state.dropped_pkts += 1

                wrote_any = False
                while primed and len(pcm_ring) >= CHUNK_BYTES and count_inflight() < max_inflight:
                    chunk = bytes(pcm_ring[:CHUNK_BYTES])
                    del pcm_ring[:CHUNK_BYTES]
                    flush_frame(chunk)
                    wrote_any = True

                if mon_on and hwo_mon is not None:
                    if mon_primed and len(mon_ring) < CHUNK_BYTES and count_mon_inflight() == 0:
                        mon_primed = False
                    if not mon_primed and len(mon_ring) >= mon_prime_bytes:
                        mon_primed = True
                    if mon_primed and len(mon_ring) > max_ring_bytes:
                        excess_m = ((len(mon_ring) - max_ring_bytes) // 2) * 2
                        if excess_m > 0:
                            del mon_ring[:excess_m]
                    while mon_primed and len(mon_ring) >= CHUNK_BYTES and count_mon_inflight() < max_inflight:
                        mchunk = bytes(mon_ring[:CHUNK_BYTES])
                        del mon_ring[:CHUNK_BYTES]
                        flush_mon_frame(mchunk)
                else:
                    mon_primed = False
                    if len(mon_ring) > 0:
                        mon_ring.clear()

            if wrote_any:
                with ring_lock:
                    cur_ms = (count_inflight() * 10.0) + (len(pcm_ring) / 48.0)
                with state.lock:
                    state.latency_ms = cur_ms
            else:
                time.sleep(0.002)

    pt = threading.Thread(target=player_loop, daemon=True)
    pt.start()

    try:
        while state.running:
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                if time.time() - last_rx > 1.2:
                    with ring_lock:
                        primed = False
                        pcm_ring.clear()
                    with state.lock:
                        state.connected = False
                        state.pkt_rate = 0.0
                        state.in_db = -90.0
                        state.out_db = -90.0
                        state.latency_ms = 0.0
                continue

            if len(data) < 516 or data[:4] not in (b"MIC1", b"MIC2"):
                continue
            in_sr = 24000 if data[:4] == b"MIC2" else 16000
            raw = data[4:]
            n_samp = len(raw) // 2
            if n_samp <= 0 or n_samp > 512:
                continue

            now = time.time()
            last_rx = now
            # Send Wi-Fi unicast lock ACK back to Cardputer every 1.5s
            if now - last_ack >= 1.5:
                try:
                    sock.sendto(b"MACK", (addr[0], port))
                except OSError:
                    pass
                last_ack = now

            with state.lock:
                gain = state.gain
                denoise = state.denoise
                gate_db = state.gate_db
                muted = state.muted
                agc_max = state.agc_max
                algo = state.algo
                aec_on = state.aec and (not state.monitor)
                recal = state.recalibrate
                state.recalibrate = False
                send_rate = state.target_rate if state.pending_rate_cmd else 0
                state.pending_rate_cmd = False

            if send_rate in (16000, 24000):
                try:
                    sock.sendto(b"RATE24" if send_rate == 24000 else b"RATE16", (addr[0], port))
                except OSError:
                    pass

            pcm_in = np.frombuffer(raw[:n_samp * 2], dtype="<i2")
            ref_len = n_samp if in_sr == 24000 else int(n_samp * 1.5)
            ref_in = loopback.pop_samples(ref_len) if aec_on else None
            pcm_out, in_db, out_db, gate_open = dsp.process_frame(
                pcm_in, in_sr, gain, denoise, gate_db, muted, recal, agc_max, algo, ref_in, aec_on
            )
            if len(pcm_out) == 0:
                continue
            raw_out = pcm_out.tobytes()
            with ring_lock:
                pcm_ring.extend(raw_out)
                if state.monitor:
                    mon_ring.extend(raw_out)

            with state.lock:
                state.connected = True
                state.peer_ip = addr[0]
                state.actual_rate = in_sr
                state.in_db = in_db
                state.out_db = out_db
                state.gate_open = gate_open

            if now - last_log >= 1.0:
                rate = pkts / (now - last_log)
                with state.lock:
                    state.pkt_rate = rate
                    lat_show = state.latency_ms
                if cli_log:
                    print(
                        f"[cardputer-mic] {addr[0]} | {rate:.1f} pkt/s | "
                        f"lat={lat_show:.0f}ms | out={out_db:.1f}dB",
                        flush=True,
                    )
                pkts = 0
                last_log = now
    finally:
        loopback.stop()
        if hwo_mon is not None:
            winmm.waveOutReset(hwo_mon)
            for mh in mon_hdrs:
                winmm.waveOutUnprepareHeader(hwo_mon, ctypes.byref(mh), ctypes.sizeof(mh))
            winmm.waveOutClose(hwo_mon)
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
    root.geometry("472x602")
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
    tk.Label(hdr, text="// 07 PC MIC · WIRELESS RX", fg=ACCENT, bg=BG, font=("Consolas", 12, "bold")).pack(side="left")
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

        bar_row = tk.Frame(row, bg=CARD)
        bar_row.pack(fill="x", pady=(3, 0))
        cur_val = [float(init_val)]

        cv = tk.Canvas(
            bar_row, height=18, bg=BG, highlightbackground=BORDER,
            highlightthickness=1, cursor="hand2",
        )

        def redraw(_ev=None):
            cv.delete("all")
            w_px = cv.winfo_width()
            if w_px < 20:
                w_px = 360
            frac = max(0.0, min(1.0, (cur_val[0] - frm) / (to - frm)))
            fill_x = int(round(frac * (w_px - 4))) + 2
            # Subtle 10-tick VFD scale grid
            for t in range(1, 10):
                tx = int((w_px * t) / 10)
                cv.create_line(tx, 2, tx, 16, fill="#0D252E")
            # Bright VFD filled bar + high-contrast thumb cursor
            if fill_x > 2:
                cv.create_rectangle(2, 3, fill_x, 15, fill=ACCENT, width=0)
            cx = max(4, min(w_px - 4, fill_x))
            cv.create_rectangle(cx - 2, 1, cx + 2, 17, fill="#FFFFFF", outline=BG, width=1)

        def apply_val(v):
            snapped = round(max(frm, min(to, v)) / res) * res
            snapped = round(snapped, 4)
            cur_val[0] = snapped
            val_lbl.config(text=fmt_fn(snapped))
            on_change(snapped)
            redraw()

        def on_drag(ev):
            w_px = max(20, cv.winfo_width())
            frac = max(0.0, min(1.0, (ev.x - 2) / (w_px - 4)))
            apply_val(frm + frac * (to - frm))

        def on_wheel(ev):
            step = res if ev.delta > 0 else -res
            apply_val(cur_val[0] + step)

        tk.Button(
            bar_row, text="-", relief="flat", bg=ACCENT_DIM, fg=ACCENT,
            font=("Consolas", 9, "bold"), width=2, bd=0,
            highlightthickness=1, highlightbackground=BORDER,
            command=lambda: apply_val(cur_val[0] - res),
        ).pack(side="left", padx=(0, 4))

        cv.pack(side="left", fill="x", expand=True)

        tk.Button(
            bar_row, text="+", relief="flat", bg=ACCENT_DIM, fg=ACCENT,
            font=("Consolas", 9, "bold"), width=2, bd=0,
            highlightthickness=1, highlightbackground=BORDER,
            command=lambda: apply_val(cur_val[0] + res),
        ).pack(side="left", padx=(4, 0))

        cv.bind("<Button-1>", on_drag)
        cv.bind("<B1-Motion>", on_drag)
        cv.bind("<MouseWheel>", on_wheel)
        cv.bind("<Configure>", redraw)
        root.after(40, redraw)
        return cv

    def set_denoise(v):
        with state.lock:
            state.denoise = v / 100.0

    def set_gate(v):
        with state.lock:
            state.gate_db = v

    def set_gain(v):
        with state.lock:
            state.gain = v

    def set_agc_max(v):
        with state.lock:
            state.agc_max = v

    add_slider(card_ctrl, "AI 降噪强度 [DENOISE]", 0, 100, 5, int(state.denoise * 100), lambda v: f"{int(v)}%", set_denoise)
    add_slider(card_ctrl, "噪声门阈值 [NOISE GATE]", -65, -15, 1, state.gate_db, lambda v: "OFF" if v <= -64.5 else f"{int(v)} dB", set_gate)
    add_slider(card_ctrl, "麦克风增益 [GAIN]", 1.0, 30.0, 0.5, state.gain, lambda v: f"{v:.1f}x", set_gain)
    add_slider(card_ctrl, "自动增益强度 [AGC BOOST]", 1.0, 8.0, 0.5, state.agc_max, lambda v: "OFF" if v <= 1.05 else f"{v:.1f}x", set_agc_max)

    # Algorithm Engine Selector (inverted VFD glow when selected)
    eng_row = tk.Frame(card_ctrl, bg=CARD)
    eng_row.pack(fill="x", padx=10, pady=(6, 4))
    tk.Label(eng_row, text="ENGINE", fg=TEXT, bg=CARD, font=("Consolas", 9, "bold")).pack(side="left")

    eng_btns = {}

    def select_algo(algo):
        with state.lock:
            state.algo = algo
        for k, btn in eng_btns.items():
            if k == algo:
                btn.config(bg=ACCENT, fg=BG)
            else:
                btn.config(bg=ACCENT_DIM, fg=TEXT)

    for key in ("raw", "wiener", "rnnoise", "gtcrn"):
        b = tk.Button(
            eng_row, text=ALGO_LABELS[key], relief="flat", font=("Consolas", 9, "bold"),
            padx=8, pady=2, bd=0, highlightthickness=1, highlightbackground=BORDER,
            command=lambda k=key: select_algo(k),
        )
        b.pack(side="right", padx=3)
        eng_btns[key] = b
    select_algo(state.algo)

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

    for mode, short_lbl in (("smooth", "100ms"), ("balanced", "50ms"), ("low", "30ms"), ("ultra", "20ms")):
        b = tk.Button(
            lat_row, text=short_lbl, relief="flat", font=("Consolas", 9, "bold"),
            padx=10, pady=2, bd=0, highlightthickness=1, highlightbackground=BORDER,
            command=lambda m=mode: select_latency(m),
        )
        b.pack(side="right", padx=3)
        lat_btns[mode] = b
    select_latency(state.latency_mode)

    # Sample Rate Selector (16kHz <-> 24kHz live toggle synced with Cardputer)
    rate_row = tk.Frame(card_ctrl, bg=CARD)
    rate_row.pack(fill="x", padx=10, pady=(0, 10))
    tk.Label(rate_row, text="SAMPLE RATE", fg=TEXT, bg=CARD, font=("Consolas", 9, "bold")).pack(side="left")

    rate_btns = {}

    def _paint_rate(sr):
        for r, btn in rate_btns.items():
            if r == sr:
                btn.config(bg=ACCENT, fg=BG)
            else:
                btn.config(bg=ACCENT_DIM, fg=TEXT)

    def select_rate(sr):
        with state.lock:
            state.target_rate = sr
            state.pending_rate_cmd = True
        _paint_rate(sr)

    for sr, lbl in ((24000, "24kHz"), (16000, "16kHz")):
        b = tk.Button(
            rate_row, text=lbl, relief="flat", font=("Consolas", 9, "bold"),
            padx=10, pady=2, bd=0, highlightthickness=1, highlightbackground=BORDER,
            command=lambda s=sr: select_rate(s),
        )
        b.pack(side="right", padx=3)
        rate_btns[sr] = b
    _paint_rate(state.target_rate)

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

    def on_aec():
        with state.lock:
            state.aec = not state.aec
            a = state.aec
        btn_aec.config(
            text="[AEC: ON]" if a else "[AEC: OFF]",
            bg=ACCENT if a else ACCENT_DIM,
            fg=BG if a else TEXT,
        )

    btn_aec = tk.Button(
        act_row, text="[AEC: ON]" if state.aec else "[AEC: OFF]", relief="flat",
        bg=ACCENT if state.aec else ACCENT_DIM, fg=BG if state.aec else TEXT,
        font=("Consolas", 9, "bold"), padx=10, pady=5, bd=0,
        highlightthickness=1, highlightbackground=BORDER, command=on_aec,
    )
    btn_aec.pack(side="left", padx=(8, 0))

    def on_monitor():
        with state.lock:
            state.monitor = not state.monitor
            mon = state.monitor
        btn_mon.config(
            text="[返听: ON]" if mon else "[返听: OFF]",
            bg=ACCENT if mon else ACCENT_DIM,
            fg=BG if mon else TEXT,
        )

    btn_mon = tk.Button(
        act_row, text="[返听: OFF]", relief="flat",
        bg=ACCENT_DIM, fg=TEXT,
        font=("Consolas", 9, "bold"), padx=10, pady=5, bd=0,
        highlightthickness=1, highlightbackground=BORDER, command=on_monitor,
    )
    btn_mon.pack(side="left", padx=(8, 0))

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
            _paint_rate(state.actual_rate)
            lbl_status.config(text=f"[LINK {ip} {state.actual_rate // 1000}k]", fg=ACCENT)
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
    ap.add_argument("--denoise", type=float, default=0.70, help="0.0..1.0 neural denoise strength")
    ap.add_argument("--gate", type=float, default=-42.0, help="Noise gate threshold in dBFS (-65 disables)")
    ap.add_argument("--latency", choices=["ultra", "low", "balanced", "smooth"], default="balanced")
    ap.add_argument("--agc", type=float, default=3.0, help="AGC max boost 1.0..8.0 (1.0 disables)")
    ap.add_argument("--algo", choices=["gtcrn", "rnnoise", "wiener", "raw"], default="gtcrn")
    ap.add_argument("--no-aec", action="store_true", help="Disable WASAPI loopback echo cancellation")
    ap.add_argument("--no-gui", action="store_true")
    args = ap.parse_args()

    state = AudioState(
        gain=args.gain,
        denoise=args.denoise,
        gate_db=args.gate,
        latency_mode=args.latency,
        agc_max=args.agc,
        algo=args.algo,
        aec=not args.no_aec,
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
