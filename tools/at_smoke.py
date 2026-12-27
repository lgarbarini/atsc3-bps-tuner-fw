#!/usr/bin/env python3
"""Smoke-test single USB-CDC (AT + log on one ACM).

Flash with:  ./tools/flash_app.sh   # features bps-track,usb-cdc

Port map (typical with debugprobe):
  /dev/ttyACM0  = probe
  /dev/ttyACM1  = BPSTuner (AT + log)

Examples:
  python3 tools/at_smoke.py
  python3 tools/at_smoke.py --port /dev/ttyACM1
"""

from __future__ import annotations

import argparse
import glob
import sys
import time

try:
    import serial
except ImportError:
    print("need pyserial: pip install pyserial", file=sys.stderr)
    sys.exit(1)


def open_port(path: str, baud: int = 115200) -> serial.Serial:
    ser = serial.Serial(path, baudrate=baud, timeout=0.5)
    time.sleep(0.2)
    ser.reset_input_buffer()
    return ser


def at_txn(ser: serial.Serial, line: str, timeout: float = 1.5) -> list[str]:
    ser.reset_input_buffer()
    ser.write((line.strip() + "\r\n").encode("ascii"))
    ser.flush()
    deadline = time.time() + timeout
    lines: list[str] = []
    buf = b""
    while time.time() < deadline:
        chunk = ser.read(256)
        if chunk:
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                s = raw.decode("ascii", errors="replace").strip("\r")
                if s:
                    lines.append(s)
                if s in ("OK", "ERROR"):
                    return lines
        else:
            time.sleep(0.02)
    return lines


def pick_port(explicit: str | None) -> str:
    if explicit:
        return explicit
    ports = sorted(glob.glob("/dev/ttyACM*"))
    # Prefer non-probe: if two+, take the last (gadget often ACM1 with probe on ACM0).
    if not ports:
        raise SystemExit("no /dev/ttyACM* found")
    if len(ports) == 1:
        return ports[0]
    return ports[-1]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", help="CDC path (default: highest ttyACM*)")
    ap.add_argument("--seconds", type=float, default=3.0, help="log listen window")
    args = ap.parse_args()

    port = pick_port(args.port)
    print(f"PORT={port}")
    ser = open_port(port)

    tests = [
        "AT",
        "ATI",
        "AT+MODE?",
        "AT+CH?",
        "AT+DELAY?",
        "AT+STATUS?",
        "AT+TIME?",
        "AT+BSID?",
        "AT+LOG?",
        "AT+LOG=0",
        "AT+LOG?",
        "AT+LOG=2",
        "AT+LOG?",
        "AT+DELAY=0",
        "AT+DELAY?",
    ]

    failed = 0
    for t in tests:
        resp = at_txn(ser, t)
        ok = any(r == "OK" for r in resp) or (
            t == "AT+BSID?" and any(r in ("OK", "ERROR") for r in resp)
        )
        if t == "AT+BSID?" and any(r in ("OK", "ERROR") for r in resp):
            ok = True
        status = "PASS" if ok else "FAIL"
        if not ok:
            failed += 1
        print(f"  {status}  {t!r} -> {resp}")

    print(f"\nLog listen ({args.seconds}s) — unsolicited lines:")
    end = time.time() + args.seconds
    while time.time() < end:
        line = ser.readline()
        if line:
            print(" ", line.decode("utf-8", errors="replace").rstrip())
        else:
            time.sleep(0.05)

    ser.close()
    print(f"\n{failed} failed" if failed else "\nall checks passed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
