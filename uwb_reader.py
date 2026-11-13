#!/usr/bin/env python3
"""
Read DW1000 ranging output from a XIAO ESP32S3 tag over serial.

Reads ONE tag. Use uwb_dual_reader.py to read both tags at once.

Expected lines from the ESP32 firmware:
    From anchor 1111	 Range: 2.34 m	 RX power: -78.52 dBm
    Ranging init; new anchor added, short address: 2222
    Anchor inactive, removed: 3333
    Tag started

Usage:
    pip install -r requirements.txt
    python3 uwb_reader.py                      # defaults to /dev/ttyACM0
    python3 uwb_reader.py --port /dev/ttyUSB0
"""

import argparse
import re
import time

import serial

ANCHORS = ("1111", "2222", "3333")
STALE_AFTER_S = 2.0  # a reading older than this is shown as stale

RANGE_RE = re.compile(
    r"From anchor\s+([0-9A-Fa-f]+)\s+Range:\s*(-?[\d.]+)\s*m\s+RX power:\s*(-?[\d.]+)\s*dBm"
)
NEW_RE = re.compile(r"new anchor added, short address:\s*([0-9A-Fa-f]+)")
GONE_RE = re.compile(r"Anchor inactive, removed:\s*([0-9A-Fa-f]+)")


def norm(addr: str) -> str:
    # Arduino prints HEX without leading zeros, in uppercase
    return addr.upper().zfill(4)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    # latest[addr] = (range_m, rx_power_dbm, timestamp)
    latest = {a: None for a in ANCHORS}

    with serial.Serial(args.port, args.baud, timeout=1) as ser:
        print(f"Listening on {args.port} @ {args.baud}")
        while True:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="ignore").strip()
            if not line:
                continue

            m = RANGE_RE.search(line)
            if m:
                addr = norm(m.group(1))
                rng = float(m.group(2))
                pwr = float(m.group(3))
                if addr not in latest:
                    print(f"[warn] range from unknown anchor {addr}")
                latest[addr] = (rng, pwr, time.time())
                print_status(latest)
                continue

            m = NEW_RE.search(line)
            if m:
                print(f"[info] anchor {norm(m.group(1))} added")
                continue

            m = GONE_RE.search(line)
            if m:
                addr = norm(m.group(1))
                print(f"[info] anchor {addr} inactive")
                latest[addr] = None
                continue

            print(f"[esp32] {line}")


def print_status(latest):
    now = time.time()
    parts = []
    for addr in ANCHORS:
        r = latest.get(addr)
        if r is None:
            parts.append(f"{addr}: ---")
        else:
            rng, pwr, ts = r
            stale = " (stale)" if now - ts > STALE_AFTER_S else ""
            parts.append(f"{addr}: {rng:6.2f} m {pwr:7.2f} dBm{stale}")
    print(" | ".join(parts))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
