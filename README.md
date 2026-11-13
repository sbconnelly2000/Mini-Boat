# Mini-Boat UWB Ranging

## Project goal

An autonomous mini boat that **slaloms between three buoys without GPS**. It navigates using only UWB ranging and IMU data.

This repository runs on a **Raspberry Pi** on the boat.

### Mission

1. **Survey:** the buoy positions aren't known ahead of time, so the boat works out where they are from its own UWB ranges.
2. **Slalom:** pass the buoys in order, **left of buoy 1, right of buoy 2, left of buoy 3**, then stop. The run ends after the third buoy; there's no return leg.
3. **Adapt:** the buoys are moored with some slack and drift. The boat keeps updating its estimate of where they are and re-plans its path while it runs (dynamic path planning).

### Course layout

- Three buoys roughly in a **straight line, about 5 m apart**, so about 10 m from first to last.
- Each buoy is moored in place, but slack in the line lets it drift around that spot.
- The exact buoy positions are **unknown** to the software at the start.

### Development plan

1. **Land testbed first:** a differential-drive **RC car** carries the same Pi, tags and IMU. The software is built and tested on land, with the anchors standing in for buoys.
2. **Move to the boat** once the software works on land. The boat will also use **differential steering**, so as much of the control code as possible should carry over unchanged.
3. Development and monitoring happen over **SSH** to the Pi.

## System overview

### On the boat (payload)

- **Raspberry Pi (Model B):** the main computer. It reads ranging data, fuses it with the IMU, estimates the boat's position and heading, and steers.
- **Two UWB tags:** each is a Seeed XIAO ESP32S3 (custom PCB) with a DWM1000 module, connected to the Pi over USB serial.
  - One tag is on the **port** side and one on the **starboard** side, about **1 m apart**. This distance may change, so code should treat it as a configurable value, not a hard-coded constant.
  - The mounting height is still open. It will be chosen based on how the RF signal interacts with the water surface (multipath and reflections), so code should treat antenna height as a configurable value too.
  - Each tag ranges to all three buoys separately. Having two tags at known positions on the boat lets the Pi estimate **heading** as well as position from UWB alone, without relying only on the IMU's magnetometer or gyro integration.
  - **Each tag's firmware will report its own identity** (port or starboard). The Pi tells the tags apart by that ID, not by which USB port they're on. See [Firmware identifier](#firmware-identifier).
- **IMU:** gives orientation and motion data, which is fused with the UWB ranges. The model isn't decided yet; most likely a **Bosch BNO-series** part connected to the **Pi over I2C**.
- **Drive:** **differential steering** (left and right thrust). The motor driver and how the Pi controls it will be whichever option is easiest once the hardware design is final.

### In the water

- **Three buoys:** each has a DWM1000 configured as a UWB **anchor**. Their short addresses are `1111`, `2222` and `3333`.
- The buoys are the fixed reference points the boat locates itself against, and also the slalom markers it steers around.

```
   [Buoy 1111]        [Buoy 2222]        [Buoy 3333]
  (anchor)            (anchor)           (anchor)
        \  \             |  |              /  /
         \  \_____ UWB two-way ranging ___/  /
          \                                 /
   ===================== BOAT =====================
     [Port tag: ESP32S3+DWM1000] <-~1 m-> [Starboard tag]
               \                       /
            USB serial            USB serial
                  \                 /
                   [Raspberry Pi] <---- [IMU]
                          |
              differential drive (L / R)
   ================================================
```

### High-level data flow

1. Each tag ranges to every buoy and prints the distance and RX power over serial.
2. The Pi reads both serial streams at once. That gives up to 6 ranges: 2 tags × 3 buoys.
3. The Pi fuses the UWB ranges with IMU data (for example with a Kalman filter) to estimate the boat's 2D position and heading in the buoy frame.
4. The buoy positions are estimated and kept up to date alongside the boat's own position, to handle the unknown starting layout and the drift.
5. A guidance layer re-plans the left-right-left slalom path as the buoy estimates change, and a differential-drive controller follows it.

### Known technical challenges

- **Collinear buoys:** because the three buoys are in a line, ranges alone can't tell which side of the line the boat is on (a mirror ambiguity). It has to be resolved some other way, such as a known starting side, the IMU and the boat's own motion, or the geometry of the two tags.
- **Self-survey:** in the current firmware the anchors don't range to each other, so the layout has to be inferred from the boat's ranges as it moves. The buoy frame can be defined by the buoys themselves, for example with buoy 1 at the origin and the x-axis along the buoy line.
- **Drift:** buoy positions have to be treated as slowly changing, not fixed.
- **Two tags, same anchors:** both tags range to the same three anchors, so they may interfere with each other or slow the update rate. The firmware may need changes if that becomes a problem.
- **RF near water:** reflections off the water surface can bias the ranges. This is part of why antenna height is still open.

### Not yet decided

- Exact IMU model
- Motor driver and how the Pi controls it
- Target speed and the update rate it needs (and so the DW1000 ranging mode)
- What to do if UWB drops out or the boat leaves the course
- Exact Raspberry Pi Model B version and OS

## Localization and planning design

This section reviews the first simulation (`path_v4.py`, the original EKF + pure-pursuit sim; it isn't in this repo yet) and describes how `slalom_sim.py` fixes its biggest gaps.

### The pipeline (kept from path_v4)

```
UWB ranges -> EKF update -> buoys in boat frame -> course tracker -> path planner
-> pure-pursuit / PID -> thruster allocation -> boat -> odometry -> EKF predict
```

What already worked well, and was kept:
- **Clean stages:** estimate, track progress, plan, control, thrust. The same structure should run unchanged on the Pi.
- **Each range is fused separately** (one antenna to one buoy at a time) with a χ² gate, so one bad reading can be rejected without losing the other antenna's reading.
- **Numerically stable (Joseph-form) covariance update** and a numerical **check of the derivatives** (`--selftest`).
- **Buoy passing is judged along the course direction**, not the boat's heading, so a swing mid-turn can't mark a buoy as passed by mistake.
- **Path planning happens in the boat frame**, using the buoys as the boat currently believes them to be.

### Decision: how the boat starts

The boat starts **still, pointing roughly at buoy 1**. It holds there for a short warm-up (3 s in the sim) before moving. This gives:
- a known starting frame: the boat is at the origin, facing +x;
- the distance to each buoy (the median of the warm-up ranges);
- a strong prior that buoy 1 is straight ahead (±8°) and the others are roughly ahead (±15°);
- the gyro bias (the average gyro reading while still).

### Gaps in path_v4 and how slalom_sim.py handles them

| # | Gap in path_v4 | Fix in `slalom_sim.py` |
|---|----------------|------------------------|
| 1 | The EKF was given the **true buoy map**. The real buoys are unknown and drift. | **EKF-SLAM:** the buoy positions are in the state, `[x, y, θ, k, b_g, b1x, b1y, b2x, b2y, b3x, b3y]`. They start from the warm-up prior and have random-walk process noise (`q_buoy`) so the filter follows drift. |
| 2 | No defined frame for a map-less system. | The frame is the **boat's start pose**. The pose starts known by definition; the buoys are the unknowns. |
| 3 | **Heading** from a ~1 m antenna baseline is weak (about ±10° per range pair at real UWB noise), and gyro bias was hidden in process noise. | **Gyro bias `b_g`** is a state, initialised during the warm-up. Heading comes mainly from the gyro plus motion. The port/starboard range difference mostly settles *which side* of the line each buoy is on (no wrong-side passes in testing). |
| 4 | **Speed** came from an open-loop thrust model. | A **speed scale `k`** is a state (`v = k · v_model`), learned from the ranges (median error about 2%). |
| 5 | All 6 ranges arrived together every step at 5 cm noise. | Ranges arrive **one at a time** at about `--range-hz` per antenna/buoy pair, with jitter, 10% dropouts, 10 cm noise, an uncalibrated common bias (+10 cm), per-device bias, and 5% reflected (NLOS) readings that read 0.3–2 m long. |
| 6 | A drifted filter could **reject every range forever**. | **Gate recovery:** after 8 rejections in a row for one buoy, that buoy's uncertainty is widened so it can be re-acquired. |
| 7 | Pure-pursuit lookahead of 2.5 m cut corners: passes within about 0.7 m even with perfect localisation. | Lookahead is **1.5 m**. |

The buoys are simulated drifting around their moorings (±0.4 m, 10 s time constant). Layouts are random: buoy 1 is 4–7 m ahead, the boat aims at it within about ±4°, and the buoy line is angled up to ±20° from the boat's heading.

### Results (100 random layouts each)

"Success" means the boat finishes the course, passes every buoy on the correct side, and never gets closer than 0.75 m (boat centre to buoy).

| Scenario | Perfect localisation | EKF-SLAM |
|----------|---------------------:|---------:|
| Default sensors (3 Hz/pair, 10 cm noise, 5% NLOS) | 100% | 97% |
| Harsher (1 Hz/pair, 15 cm noise, 10% NLOS) | 100% | 91% |

The error that matters for steering is **where the boat thinks the buoys are relative to itself**: a median of about 0.35 m at the end of a run. The global pose error is larger (median about 0.9 m) because the whole estimated map can drift as one, which doesn't affect the slalom.

### Remaining gaps (not yet in the sim)

- **Sideways drift:** the boat model is a unicycle with no sideslip, wind or current.
- **Measurement latency:** ranges are applied at the step they arrive, without correcting for timing delay.
- **Range bias** isn't estimated. Calibrate the antenna delay (`ANTENNA_DELAY` in the anchor firmware) to reduce it.
- **Re-planning on every step** can make steering chatter when estimates jump. Clearance margins don't yet grow with buoy uncertainty.
- **Safety behaviour:** no handling of lost UWB, no stop when uncertainty grows too large, no hard minimum clearance.
- **Same tag address:** both tags currently use `TAG_ADDR` `7D:00:...`. They need different addresses to range at the same time.
- **Shared config:** the sim and the Pi code should read constants (antenna baseline, buoy count, etc.) from one shared config.
- **Shared sensor interface:** put one interface in front of the estimator, planner and controller, with a sim version and a Pi version (serial UWB + BNO). Then the same code runs in the sim, on the RC car and on the boat, and logs from the RC car can be replayed through the sim.

### Running the sim

```bash
python3 slalom_sim.py                    # 50-run Monte Carlo summary (no display needed)
python3 slalom_sim.py --runs 100 --range-hz 1 --nlos 0.1 --range-std 0.15
python3 slalom_sim.py --plot --seed 8    # one run: map, error vs 2σ, speed scale and gyro bias
python3 slalom_sim.py --selftest         # numeric check of the EKF Jacobians
```

`--plot` needs a display, so run it on a laptop or use X forwarding, not plain SSH.

## Repository layout

| Path | What it is |
|------|------------|
| `firmware/tag_port/tag_port.ino` | Firmware for the port-side tag |
| `firmware/tag_starboard/tag_starboard.ino` | Firmware for the starboard-side tag |
| `uwb_reader.py` | Test script that reads **one** tag |
| `uwb_dual_reader.py` | Test script that reads **both** tags at once |
| `slalom_sim.py` | Simulation: EKF-SLAM with unknown, drifting buoys + slalom planner/controller |
| `requirements.txt` | Python dependencies |

## Tag firmware (ESP32S3)

Each tag has its own sketch under `firmware/`. In the Arduino IDE, open the `.ino` inside its folder; the IDE needs the folder and the sketch to have the same name. Both sketches are the same code, built on the `DW1000Ranging` library. They differ only in:

| | `tag_port.ino` | `tag_starboard.ino` |
|---|---|---|
| `TAG_ID` (firmware identifier) | `PORT` | `STARBOARD` |
| `TAG_ADDR` | `12:34:22:EA:82:60:3B:9C` | `56:78:22:EA:82:60:3B:9C` |

### Firmware identifier

Every line a tag prints starts with `[<TAG_ID>] `, for example `[PORT] ` or `[STARBOARD] `. The Pi uses this prefix to tell the tags apart, so it doesn't matter which USB port each tag is plugged into. The prefix is added by `printTagId()` at the start of every callback and before `Tag started`.

### Library requirement

The sketch needs a **DW1000 library patched for bit-banged SPI**. The custom PCB doesn't use the ESP32S3's hardware SPI pins for the DW1000, so the patched library drives SPI itself.

> **Do not call `SPI.begin()`** in the sketch. It conflicts with the bit-bang patch.

### Pin assignments

| Signal | XIAO pin | Purpose |
|--------|----------|---------|
| `PIN_RST` | `D0` | DW1000 reset |
| `PIN_IRQ` | `D7` | DW1000 interrupt |
| `PIN_SS`  | `D2` | DW1000 SPI chip select |

### Tag address

`TAG_ADDR` is the tag's 64-bit (8-byte) address. Every device on the network needs a unique address. The **first two bytes become the short address** the anchors use to identify a tag, so those two bytes must be different on the two tags as well (`12:34` vs `56:78`).

### Startup (`setup()`)

1. Starts serial at **115200 baud** and waits 1 s.
2. `DW1000Ranging.initCommunication(PIN_RST, PIN_SS, PIN_IRQ)` sets up the DW1000.
3. Registers three callbacks: `newRange`, `newDevice` and `inactiveDevice`.
4. `DW1000Ranging.startAsTag(TAG_ADDR, DW1000.MODE_LONGDATA_RANGE_LOWPOWER)` starts the tag. This mode is meant for longer range at lower power, at the cost of update rate.
5. Prints `Tag started`.

### Main loop (`loop()`)

`DW1000Ranging.loop()` handles the two-way ranging exchanges with the anchors and calls the callbacks below. Nothing else should block in `loop()`, or ranging slows down.

### Callbacks and serial output

Each anchor is identified by its **short address**, the first two bytes of its address, printed in hex. The anchors for this project are `1111`, `2222` and `3333`.

| Callback | When it fires | Serial output |
|----------|---------------|---------------|
| `newRange()` | A range measurement to an anchor finishes | `[PORT] From anchor 1111	 Range: 2.34 m	 RX power: -78.52 dBm` |
| `newDevice()` | A new anchor is found | `[PORT] Ranging init; new anchor added, short address: 1111` |
| `inactiveDevice()` | An anchor stops responding and is dropped | `[PORT] Anchor inactive, removed: 1111` |

Notes on the output:
- Fields are separated by tabs.
- The range is in metres and the RX power in dBm, each with 2 decimal places.
- Arduino prints hex in uppercase without leading zeros, so an anchor at `0x0ABC` prints as `ABC`. The Pi script pads short addresses back to 4 digits.

## Raspberry Pi reader (`uwb_reader.py`)

> **Current status:** there are two test scripts so far. `uwb_reader.py` reads one tag and `uwb_dual_reader.py` reads both. Localization and slalom guidance exist only in simulation (`slalom_sim.py`). Nothing runs on the Pi with live sensors yet.

The script reads one tag's serial output (with or without the `[TAG_ID]` prefix), keeps the latest range and RX power for each of the three anchors, and prints a one-line summary after each new reading. A reading more than 2 s old is marked `(stale)`.

```bash
pip install -r requirements.txt
python3 uwb_reader.py --port /dev/ttyACM0 --baud 115200
```

- The XIAO ESP32S3 usually shows up as `/dev/ttyACM0`. Run `ls /dev/ttyACM* /dev/ttyUSB*` to check.
- If you get a permission error, run `sudo usermod -aG dialout $USER`, then log out and back in.
- If your anchors use different short addresses, edit `ANCHORS` at the top of the script.

## Dual-tag test reader (`uwb_dual_reader.py`)

This script reads both tags at the same time, each on its own thread. It identifies each tag from the `[PORT]` or `[STARBOARD]` prefix, not from the serial port, and prints a status table every 0.5 s:

```
PORT       9.8 Hz | 1111:   2.34 m  -78.5 dBm  | 2222:   3.10 m  -80.1 dBm  | 3333:   7.95 m  -84.2 dBm
STARBOARD  9.6 Hz | 1111:   2.41 m  -79.0 dBm  | 2222:   2.98 m  -79.7 dBm  | 3333:   7.88 m  -83.9 dBm*
```

- **Hz** is how many ranges per second each tag is reporting, across all anchors. Use it to check whether the two tags slow each other down.
- `*` marks a reading older than 2 s, and `---` means there's no reading from that anchor.
- If a serial port disconnects, the script keeps trying to reopen it every 2 s.
- It warns about lines with no tag ID, unknown tag IDs, and the same tag ID showing up on two ports (for example, both boards flashed with the same sketch).

```bash
python3 uwb_dual_reader.py --ports /dev/ttyACM0 /dev/ttyACM1
```

## Python dependencies

**List every Python package this project uses in `requirements.txt`.**

- When you add a new import from a third-party package, add the package to `requirements.txt` in the same change.
- Pin versions (e.g. `pyserial==3.5`) so every Pi installs the same thing.
- Install with `pip install -r requirements.txt`. Don't rely on packages that just happen to be installed on one machine.
- Using a virtual environment on the Pi is recommended:
  ```bash
  python3 -m venv .venv
  source .venv/bin/activate
  pip install -r requirements.txt
  ```
