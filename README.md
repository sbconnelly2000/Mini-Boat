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

## Simulation (`slalom_sim.py`)

`slalom_sim.py` simulates the whole mission. The boat starts with **no knowledge of where the buoys are**. It has to work out the buoy positions and its own position from UWB ranges and the gyro, then steer the left-right-left slalom. It's used to develop and test the localization, planning and control before they run on the RC car or the boat.

### Using the sim

```bash
python3 slalom_sim.py                    # 50-run Monte Carlo summary (no display needed)
python3 slalom_sim.py --runs 100 --range-hz 1 --nlos 0.1 --range-std 0.15
python3 slalom_sim.py --plot --seed 8    # plot one run (needs a display)
python3 slalom_sim.py --selftest         # numeric check of the EKF Jacobians
```

| Option | Default | Meaning |
|--------|---------|---------|
| `--runs N` | 50 | Number of Monte Carlo runs |
| `--seed N` | 0 | First seed for the Monte Carlo, or the seed to plot with `--plot` |
| `--plot` | off | Run and plot one run instead of the Monte Carlo |
| `--range-hz` | 3.0 | UWB readings per second for each antenna/buoy pair |
| `--range-std` | 0.10 | UWB range noise (m) |
| `--nlos` | 0.05 | Chance that a reading is a reflection that reads long |
| `--drift` | 0.4 | How far buoys drift around their moorings (m, std) |
| `--selftest` | off | Check the EKF's hand-derived Jacobians against numerical ones |

The `--range-*`, `--nlos` and `--drift` options change the **simulated world only**. The EKF's own assumptions stay fixed (e.g. it always assumes 12 cm range noise, `EKF_RANGE_STD`), the same way the real filter won't know the true sensor noise.

Seeds are repeatable: the same seed always gives the same buoy layout and the same sensor errors. `--plot` needs a display, so run it on a laptop or with X forwarding, not plain SSH.

Main settings at the top of the file:

| Constant | Value | Meaning |
|----------|-------|---------|
| `N_BUOYS`, `BUOY_SPACING` | 3, 5.0 m | Course layout |
| `ANTENNA_BASELINE` | 1.0 m | Distance between the port and starboard UWB antennas |
| `AMPLITUDE` | 2.0 m | How far to each side of a buoy the planned path swings |
| `BASE_THROTTLE` | 0.2 | Cruise throttle for both thrusters (about 0.6 m/s) |
| `FIRST_SIDE` | +1 | +1 = pass buoy 1 on its port side, leaving it on the boat's right. Set to −1 for the mirror image. |
| `WARMUP_S` | 3.0 s | How long the boat holds still at the start |
| `MIN_CLEARANCE` | 0.75 m | Boat centre closer than this to a buoy counts as a hit |
| `DT` | 0.1 s | Control loop and IMU period |

### Reading the output

**Monte Carlo summary.** The same seeds are run in two modes. **TRUTH** gives the planner the real boat and buoy positions, which shows what the planner and controller can do with perfect knowledge. **SLAM** makes the boat estimate everything from its sensors, which is the real problem. The gap between the two is what imperfect localization costs.

| Line | Meaning |
|------|---------|
| `success` | Runs that finished, passed every buoy on the correct side, and never came closer than `MIN_CLEARANCE` |
| `not finished` / `wrong side` / `hit` | How many runs failed in each way |
| `min clearance` | Closest approach to any buoy in each run: median and worst over all runs |
| `final buoy error as seen from the boat` | How wrong the boat's idea of where each buoy is *relative to itself* is, at the end of the run. **This is what matters for steering.** |
| `final global pose / buoy error` | Error in map coordinates. It's larger because the whole estimated map can shift or rotate as one, which doesn't affect steering. |
| `speed-scale error`, `gyro-bias error` | How close the learned corrections are to the true values |
| `ranges rejected`, `gate recoveries` | Outlier readings thrown away, and how often a buoy's estimate was loosened after repeated rejections |
| `failed seeds` | Seeds to look at with `--plot --seed N` |

**Plot (`--plot`).**
- **Top: map.** The boat starts at (0, 0) facing +x.
  - Green: the true boat track.
  - Magenta dotted: the EKF's estimate of the boat.
  - Black `+`: the buoy moorings.
  - Red track and dot: the true buoy drift and final position.
  - Faint magenta track and `X`: the EKF's buoy estimates.

  Judge the estimate by whether the magenta buoys sit in the right place *relative to the magenta boat*. The whole magenta picture can be offset from the true one and the boat still steers correctly.
- **Middle:** the true position error over time against the EKF's own 2σ uncertainty. The error should stay mostly under the dashed line; if it doesn't, the filter is overconfident.
- **Bottom:** the learned speed scale (blue) and gyro bias (red) against their true values (dashed).

### Architecture

The sim has two halves that only talk through sensor data:

```
              WORLD (ground truth)                          BOAT SOFTWARE (what runs on the Pi)
  +-------------------------------------+        +-------------------------------------------------+
  | boat dynamics   buoys drifting      |  UWB   |  EKF-SLAM  ->  course   ->  path    -> pure-     |
  | (true pose)     around moorings     | -----> |  (pose +       tracker      planner    pursuit   |
  |                                     |  gyro  |   buoys)                                controller|
  |  sensor models: UWB ranges, gyro    | -----> |      ^                                    |       |
  +-------------------------------------+        |      | predict (speed model + gyro)       v       |
                 ^                               |      +--------------------------  thruster      |
                 |      port / starboard power   |                                   allocation    |
                 +-------------------------------+-------------------------------------------------+
```

- **World** (`World` class) holds the truth: where the boat and buoys really are, and the hidden sensor errors. The boat software never reads it directly. The truth is only used to score the run afterwards.
- **Boat software** sees only what the Pi would: UWB ranges as they arrive, gyro readings, and its own thrust commands.

**One run** (`run_once`):
1. Generate a random layout and world (hidden sensor errors).
2. **Warm-up:** the boat holds still for `WARMUP_S`, logging ranges and gyro.
3. **Initialize the EKF** from the warm-up data.
4. **Control loop**, every `DT` = 0.1 s, until buoy 3 is passed or 150 s runs out:
   1. EKF **update** with every UWB range that arrived during the last step.
   2. Convert the estimated buoys into the **boat frame** (x forward, y to port).
   3. **Course tracker:** check whether the next buoy has been passed.
   4. **Path planner:** build a fresh slalom path through the nearby buoys.
   5. **Controller:** pick a target on the path and compute a turn command.
   6. **Thruster allocation:** turn command → port and starboard power.
   7. **World step:** the true boat moves, buoys drift, and new ranges are generated.
   8. EKF **predict** using the speed model and the gyro.
5. **Score** the run against the truth.

### Start-up and the reference frame

There's no map and no GPS, so the sim defines the frame as **the boat's starting pose**: the origin, facing +x. The boat starts still and **pointing roughly at buoy 1**. During the warm-up:
- **Buoy distances:** the median of each buoy's ranges gives its distance. The median ignores reflected readings.
- **Buoy starting estimates:** each buoy starts straight ahead at that distance.
  - Distance uncertainty is ±0.5 m.
  - Sideways uncertainty is distance × tan(8°) for buoy 1 and distance × tan(15°) for buoys 2 and 3.
- **Gyro bias:** the average gyro reading, since the boat isn't turning.
- **Replay:** the warm-up ranges are then run through the filter. The small difference between the port and starboard antenna ranges gives each buoy's first left/right information.

### Localization: EKF-SLAM

The EKF (`SlamEKF`) estimates the boat **and** the buoys together. Its 11-value state is:

```
[x, y, θ, k, b_g, b1x, b1y, b2x, b2y, b3x, b3y]
 boat pose  speed   gyro   buoy positions
            scale   bias
```

**Predict** (every 0.1 s):
- **Speed:** v = k · v_model. `v_model` is the speed the thrust model expects from the commanded power (3 m/s at 100%, with a 1 s lag), and `k` corrects it.
- **Turn rate:** gyro − b_g.
- **Position:** the boat moves v · dt along its heading θ.
- **Uncertainty:** grows by the process noise. The buoys get `q_buoy` of noise each step, which is how the filter allows for drift and keeps listening to new ranges.

**Update** (once per UWB range as it arrives):
- The predicted range is the distance from that antenna's position (0.5 m to port or starboard of the boat's centre) to that buoy's estimated position.
- **Innovation** = measured − predicted.
- **Gate:** if innovation² / expected variance > 9 (more than 3σ off), the reading is rejected as an outlier, usually a reflection off the water.
- **Gate recovery:** if one buoy has 8 rejections in a row, its uncertainty is increased by 0.5² m² so the filter can lock back on, instead of rejecting it forever.
- **Otherwise:** a normal Kalman correction. Because everything in the state is correlated, a single range adjusts the boat pose, that buoy, the speed scale and the gyro bias together. The covariance update uses the Joseph form to stay numerically stable.

What each sensor contributes:
- **Heading** comes mainly from the gyro (with its learned bias) and from how the ranges change as the boat moves.
- **The two antennas** mostly settle which side of the boat each buoy is on. With a 1 m baseline they only give about ±10° of heading per pair of readings.

### Path planning

**Course tracker** (`CourseTracker`):
- **Pass side:** each buoy alternates, `side(j)` = `FIRST_SIDE` × (−1)^j, giving +1, −1, +1. +1 means pass on the buoy's port side, so the buoy ends up on the boat's right.
- **Passed:** a buoy counts as passed once the boat is 0.5 m beyond it, measured along the course direction at that buoy (towards the next buoy). A boat swinging round mid-turn therefore can't mark a buoy as passed by mistake. Once passed, a buoy stays passed.
- **Window:** the planner is given the previous buoy, the next buoy and the one after.

**Path planner** (`plan_path`) works in the boat frame, using the buoys where the boat currently believes them to be:
1. **Waypoints:** each buoy in the window gets a waypoint `AMPLITUDE` (2 m) to one side, on the side it must be passed on. "Side" is measured at right angles to the line between buoys.
2. **Blending:** between two buoys, the sideways offset changes smoothly from one buoy's side to the next using a half-cosine curve. This works for any order of sides, not only alternating ones.
3. **Lead-in / lead-out:** a straight lead-in from the boat to the path if needed, and a straight lead-out past the last buoy.
4. **Re-planning:** the path is rebuilt from scratch **every step**, so it always follows the latest buoy estimates. That's how the boat copes with drift.

### Control

**Pure pursuit + PID** (`PurePursuitPIDController`):
1. **Target:** find the point on the path closest to the boat, then the first point at least 1.5 m (the lookahead) further along.
2. **Heading error:** `alpha` = the angle from the boat's heading to that target point.
3. **Turn command:** `u = 0.25·alpha − 0.15·yaw_rate`. The yaw rate is the gyro minus the EKF's bias estimate, and this term damps the turning. The integral gain is 0.

A shorter lookahead follows the path more tightly. At 2.5 m it cut corners enough to come within about 0.7 m of buoys even with perfect localization; at 1.5 m it keeps about 1.3 m of clearance.

**Thruster allocation** (`allocate_thruster_power`):
- port = base − u/2, starboard = base + u/2.
- `u` is limited to ±0.4, so neither thruster goes below 0% or above 100% (no reverse).
- More starboard power turns the boat to port.

### World simulation

- **Layout** (`random_layout`):
  - Buoy 1 is 4–7 m ahead, within about ±4° of where the boat points.
  - Buoys 2 and 3 follow 5 m apart along a line angled up to ±20° from the boat's heading, plus ±0.3 m of random offset.
- **Boat dynamics:**
  - Each thruster's power × max speed gives a speed.
  - Forward speed is the average of the two; turn rate is their difference ÷ the thruster spacing (0.6 m).
  - The true speed and turn rate follow these with a lag (1 s and 0.5 s), standing in for inertia and drag.
  - The boat's true top speed is 0.85–1.15× what its software believes.
- **Buoy drift:** each buoy wanders around its mooring and is pulled back towards it, about ±0.4 m with a 10 s time constant. This mimics a buoy on a slack line.
- **Gyro:** true turn rate + a constant bias (about ±1°/s) + 0.5°/s of noise.
- **UWB ranges:** each antenna/buoy pair is measured about `--range-hz` times a second at slightly irregular times, with 10% of readings dropped. Each reading is:
  - the true antenna-to-buoy distance,
  - \+ a 10 cm common bias (uncalibrated antenna delay),
  - \+ ±5 cm bias per tag and per anchor,
  - \+ 10 cm random noise,
  - \+ with 5% chance, a reflection that adds 0.3–2 m.

### Scoring

For each buoy, the sim records the true closest distance and which side of the boat the buoy was on at that moment. A run **succeeds** if:
- the tracker finished,
- every buoy was passed on the side the tracker asked for, and
- no closest distance was under `MIN_CLEARANCE`.

### Results (100 random layouts each)

| Scenario | Perfect localization (TRUTH) | Estimated (SLAM) |
|----------|---------------------:|---------:|
| Default sensors (3 Hz/pair, 10 cm noise, 5% NLOS) | 100% | 97% |
| Harsher (1 Hz/pair, 15 cm noise, 10% NLOS) | 100% | 91% |

- No run under the default settings passed a buoy on the wrong side. The failures were close passes.
- At the end of a run, the median error in where the boat thinks the buoys are relative to itself is about 0.35 m.

### Not yet in the sim

- **Sideways drift:** the boat model has no sideslip, wind or current.
- **Measurement latency:** ranges are applied at the step they arrive, without correcting for timing delay.
- **Range bias** isn't estimated. Calibrate the antenna delay (`ANTENNA_DELAY` in the anchor firmware) to reduce it.
- **Re-planning on every step** can make steering chatter when estimates jump. Clearance margins don't yet grow with buoy uncertainty.
- **Safety behaviour:** no handling of lost UWB, no stop when uncertainty grows too large, no hard minimum clearance.
- **Same tag address:** both tags currently use `TAG_ADDR` `7D:00:...`. They need different addresses to range at the same time.
- **Shared config:** the sim and the Pi code should read constants (antenna baseline, buoy count, etc.) from one shared config.
- **Shared sensor interface:** put one interface in front of the estimator, planner and controller, with a sim version and a Pi version (serial UWB + BNO). Then the same code runs in the sim, on the RC car and on the boat, and logs from the RC car can be replayed through the sim.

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
