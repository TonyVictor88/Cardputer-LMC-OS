#!/usr/bin/env python3
"""Push live LMC / Dual-3080 / VIVIAN telemetry to M5Stack Cardputer over USB Serial."""

import argparse
import json
import subprocess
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


def collect_snapshot():
    s8080, b8080 = probe_http("http://127.0.0.1:8080/v1/models")
    s8085, b8085 = probe_http("http://127.0.0.1:8085/v1/models")
    s8115, _ = probe_http("http://127.0.0.1:8115/v1/models")
    s3210, _ = probe_http("http://127.0.0.1:3210/api/health")
    s3220, b3220 = probe_http("http://127.0.0.1:3220/api/vivian/awareness-state")

    model = "offline"
    for body in (b8080, b8085):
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
    return {
        "lmc": "OK" if s8080 == 200 else "DOWN",
        "model": model,
        "p8080": 1 if s8080 == 200 else 0,
        "p8085": 1 if s8085 == 200 else 0,
        "p8115": 1 if s8115 == 200 else 0,
        "p3210": 1 if s3210 == 200 else 0,
        "p3220": 1 if s3220 == 200 else 0,
        "g0u": round(g0[0], 2),
        "g0t": round(g0[1], 1),
        "g0c": g0[2],
        "g1u": round(g1[0], 2),
        "g1t": round(g1[1], 1),
        "g1c": g1[2],
        "gear": gear,
        "tps": 0.0,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--interval", type=float, default=2.0)
    args = ap.parse_args()

    print(f"[cardputer-bridge] streaming LMC telemetry -> {args.port} @ {args.baud}")
    while True:
        try:
            with serial.Serial(args.port, args.baud, timeout=1) as ser:
                while True:
                    snap = collect_snapshot()
                    line = json.dumps(snap, ensure_ascii=False) + "\n"
                    ser.write(line.encode("utf-8"))
                    time.sleep(args.interval)
        except Exception as e:
            print(f"[cardputer-bridge] reconnecting ({e})...")
            time.sleep(3.0)


if __name__ == "__main__":
    main()
