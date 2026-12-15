#!/usr/bin/env python3
"""Push live LMC / Dual-3080 / VIVIAN telemetry to M5Stack Cardputer-Adv LMC-OS over USB Serial."""

import argparse
import ctypes
import hashlib
import http.server
import json
import os
import re
import shutil
import socket
import subprocess
import threading
import time
import urllib.request
import serial


def probe_http(url: str, timeout: float = 0.8):
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            body = r.read().decode("utf-8", errors="replace")
            return r.status, body
    except Exception:
        return 0, ""


def probe_tps():
    for port in (8116, 8081, 8085):
        st, body = probe_http(f"http://127.0.0.1:{port}/metrics", timeout=0.4)
        if st == 200 and body:
            m = re.search(r"llamacpp:predicted_tokens_seconds\s+([0-9.]+)", body)
            if m:
                try:
                    return float(m.group(1))
                except Exception:
                    pass
    return 0.0


def read_gpus():
    out = []
    try:
        raw = subprocess.check_output(
            [
                "nvidia-smi",
                "--query-gpu=memory.used,memory.total,temperature.gpu",
                "--format=csv,noheader,nounits",
            ],
            text=True,
            timeout=2.0,
        )
        for line in raw.strip().splitlines():
            parts = [p.strip() for p in line.split(",")]
            if len(parts) >= 3:
                out.append((float(parts[0]) / 1024.0, float(parts[1]) / 1024.0, int(float(parts[2]))))
    except Exception:
        pass
    while len(out) < 2:
        out.append((0.0, 20.0, 0))
    return out[0], out[1]


_PREV_IDLE = 0
_PREV_TOT = 0


def read_win_resources():
    global _PREV_IDLE, _PREV_TOT
    cpu_pct = 0.0
    try:
        class FILETIME(ctypes.Structure):
            _fields_ = [("dwLowDateTime", ctypes.c_uint32), ("dwHighDateTime", ctypes.c_uint32)]
        idle, kernel, user = FILETIME(), FILETIME(), FILETIME()
        if ctypes.windll.kernel32.GetSystemTimes(ctypes.byref(idle), ctypes.byref(kernel), ctypes.byref(user)):
            i = (idle.dwHighDateTime << 32) | idle.dwLowDateTime
            k = (kernel.dwHighDateTime << 32) | kernel.dwLowDateTime
            u = (user.dwHighDateTime << 32) | user.dwLowDateTime
            tot = k + u
            if _PREV_TOT > 0 and tot > _PREV_TOT:
                cpu_pct = max(0.0, min(100.0, (1.0 - (i - _PREV_IDLE) / (tot - _PREV_TOT)) * 100.0))
            _PREV_IDLE, _PREV_TOT = i, tot
    except Exception:
        pass

    ram_used_gb, ram_total_gb = 0.0, 0.0
    try:
        class MEMORYSTATUSEX(ctypes.Structure):
            _fields_ = [
                ("dwLength", ctypes.c_uint32), ("dwMemoryLoad", ctypes.c_uint32),
                ("ullTotalPhys", ctypes.c_uint64), ("ullAvailPhys", ctypes.c_uint64),
                ("ullTotalPageFile", ctypes.c_uint64), ("ullAvailPageFile", ctypes.c_uint64),
                ("ullTotalVirtual", ctypes.c_uint64), ("ullAvailVirtual", ctypes.c_uint64),
                ("sullAvailExtendedVirtual", ctypes.c_uint64),
            ]
        ms = MEMORYSTATUSEX()
        ms.dwLength = ctypes.sizeof(MEMORYSTATUSEX)
        if ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(ms)):
            ram_total_gb = ms.ullTotalPhys / (1024 ** 3)
            ram_used_gb = (ms.ullTotalPhys - ms.ullAvailPhys) / (1024 ** 3)
    except Exception:
        pass

    dsk_c, dsk_j = 0, 0
    try:
        du = shutil.disk_usage("C:/")
        dsk_c = int(round(du.used * 100 / max(1, du.total)))
    except Exception:
        pass
    try:
        du = shutil.disk_usage("J:/")
        dsk_j = int(round(du.used * 100 / max(1, du.total)))
    except Exception:
        pass
    return round(cpu_pct, 1), round(ram_used_gb, 1), round(ram_total_gb, 1), dsk_c, dsk_j


FW_BIN_PATH = r"J:\AI PROJECTS\CARDPUTER PRJS\Cardputer-Adv-v1.1\_firmware-sd-bin\LMC-OS-Cardputer-Adv.bin"


def get_fw_md5() -> str:
    try:
        h = hashlib.md5()
        with open(FW_BIN_PATH, "rb") as f:
            while True:
                b = f.read(65536)
                if not b:
                    break
                h.update(b)
        return h.hexdigest()
    except Exception:
        return ""


def get_lan_ip() -> str:
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip.startswith("192.168."):
                return ip
    except Exception:
        pass
    return ""


class FwHandler(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith("/firmware.bin") and os.path.isfile(FW_BIN_PATH):
            sz = os.path.getsize(FW_BIN_PATH)
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Length", str(sz))
            self.end_headers()
            with open(FW_BIN_PATH, "rb") as f:
                while True:
                    b = f.read(32768)
                    if not b:
                        break
                    self.wfile.write(b)
        else:
            self.send_response(404)
            self.end_headers()

    def log_message(self, *args):
        pass


def collect_snapshot():
    s8080, b8080 = probe_http("http://127.0.0.1:8080/v1/models")
    s8085, b8085 = probe_http("http://127.0.0.1:8085/v1/models")
    s8115, _ = probe_http("http://127.0.0.1:8115/v1/models")
    s8116, b8116 = probe_http("http://127.0.0.1:8116/v1/models")
    s3210, _ = probe_http("http://127.0.0.1:3210/api/health")
    s3220, b3220 = probe_http("http://127.0.0.1:3220/api/vivian/awareness-state")

    model = "offline"
    for body in (b8116, b8080, b8085):
        if body:
            try:
                j = json.loads(body)
                data = j.get("data") or []
                if data and isinstance(data[0], dict):
                    model = str(data[0].get("id") or "online")
                    break
            except Exception:
                pass

    gear = "unknown"
    if b3220:
        try:
            gear = str(json.loads(b3220).get("gear") or "unknown")
        except Exception:
            pass

    g0, g1 = read_gpus()
    cpu, ramu, ramt, dskc, dskj = read_win_resources()
    return {
        "lmc": "OK" if (s8080 == 200 or s8116 == 200) else "DOWN",
        "model": model,
        "p8080": 1 if s8080 == 200 else 0,
        "p8085": 1 if s8085 == 200 else 0,
        "p8115": 1 if (s8115 == 200 or s8116 == 200) else 0,
        "p3210": 1 if s3210 == 200 else 0,
        "p3220": 1 if s3220 == 200 else 0,
        "g0u": round(g0[0], 2),
        "g0t": round(g0[1], 1),
        "g0c": g0[2],
        "g1u": round(g1[0], 2),
        "g1t": round(g1[1], 1),
        "g1c": g1[2],
        "gear": gear,
        "tps": round(probe_tps(), 1),
        "cpu": cpu,
        "ramu": ramu,
        "ramt": ramt,
        "dskc": dskc,
        "dskj": dskj,
        "fwip": get_lan_ip(),
        "fwmd5": get_fw_md5(),
    }


def get_broadcast_targets() -> list[str]:
    targets = {"255.255.255.255"}
    try:
        hostname = socket.gethostname()
        for info in socket.getaddrinfo(hostname, None, socket.AF_INET):
            ip = info[4][0]
            if ip and not ip.startswith("127.") and not ip.startswith("169.254."):
                parts = ip.split(".")
                if len(parts) == 4:
                    targets.add(f"{parts[0]}.{parts[1]}.{parts[2]}.255")
    except Exception:
        pass
    return sorted(targets)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--interval", type=float, default=1.5)
    ap.add_argument("--udp-port", type=int, default=19888)
    ap.add_argument("--ota-port", type=int, default=19889)
    args = ap.parse_args()

    try:
        srv = http.server.ThreadingHTTPServer(("0.0.0.0", args.ota_port), FwHandler)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
    except Exception:
        pass

    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    targets = get_broadcast_targets()
    print(f"[cardputer-bridge] streaming LMC telemetry -> {args.port} @ {args.baud} + UDP:{args.udp_port} {targets}", flush=True)

    ser = None
    while True:
        snap = collect_snapshot()
        payload = (json.dumps(snap, ensure_ascii=False) + "\n").encode("utf-8")
        for bcast in get_broadcast_targets():
            try:
                udp.sendto(payload, (bcast, args.udp_port))
            except Exception:
                pass
        try:
            if ser is None or not ser.is_open:
                ser = serial.Serial()
                ser.port = args.port
                ser.baudrate = args.baud
                ser.timeout = 1
                ser.write_timeout = 1
                ser.dtr = False
                ser.rts = False
                ser.open()
            ser.write(payload)
            ser.flush()
        except Exception:
            if ser is not None:
                try:
                    ser.close()
                except Exception:
                    pass
                ser = None
        time.sleep(args.interval)


if __name__ == "__main__":
    main()
