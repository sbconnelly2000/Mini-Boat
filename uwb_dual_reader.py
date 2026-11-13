#!/usr/bin/env python3
"""
Read both DW1000 tags (port and starboard) at the same time, for testing.

The tag firmware doesn't print an ID, so each tag is identified by the
serial port it's plugged into. Tell the script which port is which:

    pip install -r requirements.txt
    python3 uwb_dual_reader.py --port-tag /dev/ttyACM0 --starboard-tag /dev/ttyACM1

Expected lines from each tag:
    From anchor 1111	 Range: 2.34 m	 RX power: -78.52 dBm
    Ranging init; new anchor added, short address: 2222
    Anchor inactive, removed: 3333
    Tag started
"""

import argparse
import re
import threading
import time

import serial

TAGS = ("PORT", "STARBOARD")
ANCHORS = ("1111", "2222", "3333")
STALE_AFTER_S = 2.0   # a reading older than this is shown as stale
PRINT_PERIOD_S = 0.5  # how often the status table is printed

RANGE_RE = re.compile(
    r"From anchor\s+([0-9A-Fa-f]+)\s+Range:\s*(-?[\d.]+)\s*m\s+RX power:\s*(-?[\d.]+)\s*dBm"
)
NEW_RE = re.compile(r"new anchor added, short address:\s*([0-9A-Fa-f]+)")
GONE_RE = re.compile(r"Anchor inactive, removed:\s*([0-9A-Fa-f]+)")

print_lock = threading.Lock()


def log(msg):
    with print_lock:
        print(msg, flush=True)


def norm(addr: str) -> str:
    # Arduino prints HEX without leading zeros, in uppercase
    return addr.upper().zfill(4)


class State:
    def __init__(self):
        self.lock = threading.Lock()
        # latest[(tag, anchor)] = (range_m, rx_power_dbm, timestamp)
        self.latest = {}
        # how many ranges each tag reported since the last status print
        self.counts = {t: 0 for t in TAGS}


def handle_line(tag, line, state):
    m = RANGE_RE.search(line)
    if m:
        addr = norm(m.group(1))
        with state.lock:
            state.latest[(tag, addr)] = (float(m.group(2)), float(m.group(3)), time.time())
            state.counts[tag] += 1
        if addr not in ANCHORS:
            log(f"[warn] {tag}: range from unknown anchor {addr}")
        return

    m = NEW_RE.search(line)
    if m:
        log(f"[info] {tag}: anchor {norm(m.group(1))} added")
        return

    m = GONE_RE.search(line)
    if m:
        addr = norm(m.group(1))
        with state.lock:
            state.latest.pop((tag, addr), None)
        log(f"[info] {tag}: anchor {addr} inactive")
        return

    log(f"[{tag}] {line}")


def reader(tag, port, baud, state, stop):
    # Reopen the port if the ESP32 is unplugged or resets.
    while not stop.is_set():
        try:
            with serial.Serial(port, baud, timeout=1) as ser:
                log(f"[info] {tag}: opened {port}")
                while not stop.is_set():
                    raw = ser.readline()
                    if not raw:
                        continue
                    line = raw.decode("utf-8", errors="ignore").strip()
                    if line:
                        handle_line(tag, line, state)
        except serial.SerialException as e:
            log(f"[warn] {tag} ({port}): {e} (retrying in 2 s)")
            stop.wait(2)


def print_status(state, elapsed):
    now = time.time()
    rows = []
    with state.lock:
        for tag in TAGS:
            hz = state.counts[tag] / elapsed if elapsed > 0 else 0.0
            state.counts[tag] = 0
            parts = []
            for addr in ANCHORS:
                r = state.latest.get((tag, addr))
                if r is None:
                    parts.append(f"{addr}: ---")
                else:
                    rng, pwr, ts = r
                    stale = "*" if now - ts > STALE_AFTER_S else " "
                    parts.append(f"{addr}: {rng:6.2f} m {pwr:6.1f} dBm{stale}")
            rows.append(f"{tag:<9} {hz:4.1f} Hz | " + " | ".join(parts))
    log("\n".join(rows) + "\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port-tag", default="/dev/ttyACM0",
                    help="serial port of the port-side tag")
    ap.add_argument("--starboard-tag", default="/dev/ttyACM1",
                    help="serial port of the starboard-side tag")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()

    ports = {"PORT": args.port_tag, "STARBOARD": args.starboard_tag}
    if ports["PORT"] == ports["STARBOARD"]:
        ap.error("--port-tag and --starboard-tag must be different serial ports")

    state = State()
    stop = threading.Event()
    threads = [
        threading.Thread(target=reader, args=(tag, p, args.baud, state, stop), daemon=True)
        for tag, p in ports.items()
    ]
    for t in threads:
        t.start()

    log(f"PORT tag on {ports['PORT']}, STARBOARD tag on {ports['STARBOARD']} @ {args.baud} "
        f"(* = reading older than {STALE_AFTER_S:.0f} s)")
    last = time.time()
    try:
        while True:
            time.sleep(PRINT_PERIOD_S)
            now = time.time()
            print_status(state, now - last)
            last = now
    except KeyboardInterrupt:
        stop.set()
        for t in threads:
            t.join(timeout=2)


if __name__ == "__main__":
    main()
