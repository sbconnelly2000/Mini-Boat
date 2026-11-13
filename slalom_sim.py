#!/usr/bin/env python3
"""
Slalom simulation v5: EKF-SLAM with unknown, drifting buoys.

Builds on the path_v4 simulation (EKF + pure pursuit) and fixes its biggest gaps
(see README, "Localization and planning design"):

  1. Buoy positions are UNKNOWN. They are part of the EKF state, initialised from
     ranges measured while the boat sits still pointing at buoy 1, and given
     random-walk process noise so the filter follows drift.
  2. The frame is the boat's start pose (origin, heading +x), so no map is needed.
  3. Gyro bias and a speed scale factor are estimated, not hidden in process noise.
  4. UWB ranges arrive one at a time at a realistic rate, with dropouts, 10 cm noise,
     uncalibrated per-device bias and NLOS outliers (not all 6 every step).
  5. Gate recovery: if a buoy's ranges keep failing the gate, its uncertainty is
     widened so the filter can re-acquire it instead of locking out for good.

Usage:
  python slalom_sim.py                   # Monte Carlo over random layouts, prints a summary
  python slalom_sim.py --runs 200
  python slalom_sim.py --plot --seed 3   # one run, plotted
  python slalom_sim.py --selftest        # numeric checks of the EKF Jacobians
"""
import argparse

import numpy as np

# ==============================================================================
# 0. CONFIG
# ==============================================================================

N_BUOYS = 3
BUOY_SPACING = 5.0        # m, nominal gap between buoys
ANTENNA_BASELINE = 1.0    # m, port-to-starboard UWB antenna separation
THRUSTER_SPACING = 0.6    # m, lever arm between the two thrusters
MAX_THRUST_SPEED = 3.0    # m/s at 100 % power (nominal, what the boat's software believes)
DT = 0.1                  # s, control / IMU period
AMPLITUDE = 2.0           # m, slalom swing either side of the buoy line
BASE_THROTTLE = 0.2
FIRST_SIDE = +1           # +1: pass buoy 1 on its port side (buoy ends up to starboard of the boat)
WARMUP_S = 3.0            # s the boat holds still at the start (initial ranges + gyro bias)
MIN_CLEARANCE = 0.75      # m, boat centre to buoy; anything closer counts as a hit
EKF_RANGE_STD = 0.12      # m, range noise the EKF assumes

# EKF state layout: [x, y, theta, speed_scale, gyro_bias, b1x, b1y, b2x, b2y, ...]
IX, IY, ITH, IK, IBG = range(5)
NPOSE = 5


def bslice(j):
    """State slice holding buoy j's (x, y)."""
    return slice(NPOSE + 2 * j, NPOSE + 2 * j + 2)


def wrap_angle(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def global_to_boat(points, pose):
    """Express global 2-D points in the boat frame (x forward, y to port)."""
    x, y, theta = pose
    c, s = np.cos(theta), np.sin(theta)
    R = np.array([[c, s], [-s, c]])
    return (np.asarray(points, dtype=float) - np.array([x, y])) @ R.T


def boat_to_global(points, pose):
    x, y, theta = pose
    c, s = np.cos(theta), np.sin(theta)
    R = np.array([[c, -s], [s, c]])
    return np.asarray(points, dtype=float) @ R.T + np.array([x, y])


# ==============================================================================
# 1. EKF-SLAM
# ==============================================================================

class SlamEKF:
    """
    State: boat pose (x, y, theta), speed scale k, gyro bias b_g, and every buoy (x, y).

    predict(): unicycle dead reckoning with v = k * v_model and yaw rate = gyro - b_g.
    update():  one scalar range (one antenna, one buoy) at a time, chi-square gated.
    """
    GATE_CHI2 = 9.0          # 1-DOF gate, 3 sigma
    RECOVER_AFTER = 8        # consecutive rejections of one buoy before widening it
    RECOVER_VAR = 0.5 ** 2   # m^2 added to that buoy's covariance

    def __init__(self, buoys0, buoy_std, gyro_bias0, gyro_bias_std,
                 antenna_baseline=ANTENNA_BASELINE, range_std=EKF_RANGE_STD,
                 speed_scale_std=0.2, q_pos=2e-3, q_theta=np.radians(1.0) ** 2,
                 q_k=1e-4, q_bg=np.radians(0.05) ** 2, q_buoy=0.03):
        buoys0 = np.asarray(buoys0, dtype=float)
        self.nb = len(buoys0)
        self.n = NPOSE + 2 * self.nb
        self.x = np.zeros(self.n)
        self.x[IK] = 1.0
        self.x[IBG] = gyro_bias0
        self.x[NPOSE:] = buoys0.ravel()
        # Pose is (almost) exactly known: the frame is defined by the start pose.
        p0 = [1e-6, 1e-6, 1e-6, speed_scale_std ** 2, gyro_bias_std ** 2]
        self.P = np.diag(p0 + list((np.asarray(buoy_std, dtype=float) ** 2).ravel()))
        self.half_d = 0.5 * antenna_baseline
        self.R = range_std ** 2
        # Continuous-time process noise densities (per second), scaled by dt in predict().
        # q_buoy lets the buoys wander, which is how the filter follows drift.
        self.q = np.array([q_pos, q_pos, q_theta, q_k, q_bg] + [q_buoy] * (2 * self.nb))
        self.rejects = np.zeros(self.nb, dtype=int)
        self.n_rejected = 0
        self.n_recoveries = 0

    @property
    def pose(self):
        return self.x[:3].copy()

    @property
    def buoys(self):
        return self.x[NPOSE:].reshape(self.nb, 2).copy()

    @staticmethod
    def motion(x, v_model, gyro, dt):
        """Motion model f(x) and its Jacobian F."""
        th, k, bg = x[ITH], x[IK], x[IBG]
        c, s = np.cos(th), np.sin(th)
        v = k * v_model
        xn = x.copy()
        xn[IX] += v * c * dt
        xn[IY] += v * s * dt
        xn[ITH] = wrap_angle(th + (gyro - bg) * dt)
        F = np.eye(len(x))
        F[IX, ITH], F[IX, IK] = -v * s * dt, v_model * c * dt
        F[IY, ITH], F[IY, IK] = v * c * dt, v_model * s * dt
        F[ITH, IBG] = -dt
        return xn, F

    def predict(self, v_model, gyro, dt):
        self.x, F = self.motion(self.x, v_model, gyro, dt)
        self.P = F @ self.P @ F.T + np.diag(self.q * dt)

    def range_model(self, side, j, x=None):
        """Range h(x) from one antenna (side=+1 port, -1 starboard) to buoy j, and dh/dx."""
        x = self.x if x is None else x
        c, s = np.cos(x[ITH]), np.sin(x[ITH])
        ax = x[IX] - side * self.half_d * s
        ay = x[IY] + side * self.half_d * c
        bx, by = x[bslice(j)]
        dx, dy = bx - ax, by - ay
        r = np.hypot(dx, dy)
        H = np.zeros(len(x))
        if r < 1e-9:
            return r, H
        H[IX], H[IY] = -dx / r, -dy / r
        H[ITH] = side * (self.half_d / r) * (dx * c + dy * s)
        H[bslice(j)] = dx / r, dy / r
        return r, H

    def update(self, side, j, z):
        r_pred, H = self.range_model(side, j)
        if r_pred < 1e-3:
            return False
        S = H @ self.P @ H + self.R
        innov = z - r_pred
        if innov ** 2 / S > self.GATE_CHI2:              # NLOS / outlier
            self.n_rejected += 1
            self.rejects[j] += 1
            if self.rejects[j] >= self.RECOVER_AFTER:    # lost this buoy: widen it, re-acquire
                sl = bslice(j)
                self.P[sl, sl] += self.RECOVER_VAR * np.eye(2)
                self.rejects[j] = 0
                self.n_recoveries += 1
            return False
        self.rejects[j] = 0
        K = self.P @ H / S
        self.x += K * innov
        self.x[ITH] = wrap_angle(self.x[ITH])
        I_KH = np.eye(self.n) - np.outer(K, H)
        self.P = I_KH @ self.P @ I_KH.T + self.R * np.outer(K, K)   # Joseph form
        return True


def init_ekf_from_warmup(ranges, gyro_samples, n_buoys,
                         bearing_std=(np.radians(8.0), np.radians(15.0)), **ekf_kwargs):
    """
    Build the EKF from data logged while the boat sat still at the origin pointing at buoy 1.

    Each buoy starts straight ahead (bearing 0) at its median measured distance, with a
    lateral uncertainty set by `bearing_std` (first entry for buoy 1, second for the rest).
    The warm-up ranges are then replayed through the filter; the port/starboard range
    difference gives each buoy's first lateral (left/right) information.
    """
    half_d = 0.5 * ANTENNA_BASELINE
    buoys0, std = [], []
    for j in range(n_buoys):
        rs = [r for _, jj, r in ranges if jj == j]
        if not rs:
            raise RuntimeError(f"no ranges to buoy {j + 1} during warm-up")
        r = float(np.median(rs))
        x0 = np.sqrt(max(r ** 2 - half_d ** 2, 0.01))
        b_std = bearing_std[min(j, len(bearing_std) - 1)]
        buoys0.append([x0, 0.0])
        std.append([0.5, max(0.5, x0 * np.tan(b_std))])
    g = np.asarray(gyro_samples, dtype=float)
    ekf = SlamEKF(buoys0, std, g.mean(), g.std() / np.sqrt(len(g)) + np.radians(0.1), **ekf_kwargs)
    for side, j, r in ranges:
        ekf.update(side, j, r)
    return ekf


# ==============================================================================
# 2. COURSE STATE + PLANNER  (unchanged from path_v4)
# ==============================================================================

class CourseTracker:
    """
    Tracks which buoy is next and which side each buoy must be passed on.

    side = +1 : path passes on the buoy's port side (buoy ends up to starboard of the boat)
    side = -1 : path passes on the buoy's starboard side
    """
    def __init__(self, n_buoys, first_side=FIRST_SIDE, pass_margin=0.5):
        self.n = n_buoys
        self.first_side = first_side
        self.pass_margin = pass_margin
        self.next_idx = 0

    def side(self, j):
        return self.first_side * (-1) ** j

    def update(self, rel_buoys):
        """Advance past every buoy the boat has got beyond, measured along the course direction."""
        b = np.asarray(rel_buoys, dtype=float)
        while self.next_idx < self.n:
            j = self.next_idx
            if self.n == 1:
                course_dir = np.array([1.0, 0.0])
            elif j + 1 < self.n:
                course_dir = b[j + 1] - b[j]
            else:
                course_dir = b[j] - b[j - 1]
            course_dir = course_dir / max(1e-9, np.linalg.norm(course_dir))
            if -b[j] @ course_dir < self.pass_margin:
                break
            self.next_idx += 1

    @property
    def finished(self):
        return self.next_idx >= self.n

    def window(self, include_prev=True, n_ahead=2):
        lo = max(0, self.next_idx - 1) if include_prev else self.next_idx
        hi = min(self.n - 1, self.next_idx + n_ahead - 1)
        return list(range(lo, hi + 1))


def _left_normal(vec):
    u = vec / max(1e-9, np.linalg.norm(vec))
    return np.array([-u[1], u[0]])


def plan_path(rel_buoys, idxs, sides, amplitude=AMPLITUDE, pts_per_seg=40, lead_out=20.0):
    """Half-cosine slalom path through buoys `idxs`, in the frame of `rel_buoys`."""
    b = np.asarray(rel_buoys, dtype=float)[idxs]
    s = np.asarray(sides, dtype=float)

    if len(b) == 1:
        end_dir = np.array([1.0, 0.0])
        path = (b[0] + s[0] * amplitude * _left_normal(end_dir))[None, :]
    else:
        t = np.linspace(0.0, 1.0, pts_per_seg, endpoint=False)[:, None]
        w_start = 0.5 * (1.0 + np.cos(np.pi * t))
        pieces = []
        for j in range(len(b) - 1):
            chord = b[j + 1] - b[j]
            offset = amplitude * (s[j] * w_start + s[j + 1] * (1.0 - w_start))
            pieces.append(b[j] + t * chord + offset * _left_normal(chord))
        end_dir = b[-1] - b[-2]
        pieces.append((b[-1] + s[-1] * amplitude * _left_normal(end_dir))[None, :])
        path = np.vstack(pieces)

    if path[0, 0] > 0.0:
        lead = np.linspace([0.0, 0.0], path[0], 15, endpoint=False)
        path = np.vstack([lead, path])
    end_dir = end_dir / max(1e-9, np.linalg.norm(end_dir))
    return np.vstack([path, path[-1] + np.outer(np.linspace(1.0, lead_out, 10), end_dir)])


# ==============================================================================
# 3. CONTROL  (unchanged from path_v4)
# ==============================================================================

class PurePursuitPIDController:
    """
    Pure-pursuit target + PID on the heading error: u = kp*alpha + ki*int(alpha) - kd*yaw_rate.

    Lookahead is 1.5 m (path_v4 used 2.5 m). At 2.5 m pure pursuit cut the slalom corners
    enough to pass within ~0.7 m of buoys even with perfect localisation.
    """
    def __init__(self, lookahead_dist=1.5, kp=0.25, ki=0.0, kd=0.15, max_integral=0.5):
        self.L, self.kp, self.ki, self.kd = lookahead_dist, kp, ki, kd
        self.max_integral = max_integral
        self.integral = 0.0

    def select_target(self, path):
        d = np.linalg.norm(path, axis=1)
        i0 = int(np.argmin(d))
        ahead = np.where(d[i0:] >= self.L)[0]
        return path[i0 + ahead[0]] if len(ahead) else path[-1]

    def compute(self, path, yaw_rate, dt):
        tx, ty = self.select_target(path)
        alpha = np.arctan2(ty, tx)
        self.integral = np.clip(self.integral + alpha * dt, -self.max_integral, self.max_integral)
        return self.kp * alpha + self.ki * self.integral - self.kd * yaw_rate


def allocate_thruster_power(u, base_throttle):
    u_max = 2.0 * min(base_throttle, 1.0 - base_throttle)
    u = float(np.clip(u, -u_max, u_max))
    return base_throttle - 0.5 * u, base_throttle + 0.5 * u


class SpeedEstimator:
    """Nominal thrust-to-speed model through a first-order lag. The EKF corrects its scale."""
    def __init__(self, max_speed=MAX_THRUST_SPEED, tau=1.0):
        self.max_speed, self.tau, self.v = max_speed, tau, 0.0

    def update(self, port_pwr, stbd_pwr, dt):
        v_cmd = 0.5 * (port_pwr + stbd_pwr) * self.max_speed
        self.v += (v_cmd - self.v) * min(1.0, dt / self.tau)
        return self.v


# ==============================================================================
# 4. WORLD SIMULATION (ground truth + sensors)
# ==============================================================================

class World:
    """
    Ground truth. The frame is the boat's start pose, so the boat starts at (0, 0, 0).

    Buoys drift around their moorings (Ornstein-Uhlenbeck, std `drift_std`, time constant
    `drift_tau`). Each antenna/buoy pair is ranged at about `range_hz` with jitter and
    dropouts. Range error = common bias (uncalibrated antenna delay) + per-device bias
    + white noise + occasional NLOS (reads long).
    """
    def __init__(self, rng, moorings, speed_scale=1.0, tau_v=1.0, tau_r=0.5,
                 gyro_bias=0.0, gyro_noise=np.radians(0.5),
                 range_std=0.10, range_bias_common=0.10, range_bias_device_std=0.05,
                 nlos_prob=0.05, range_hz=3.0, dropout=0.1,
                 drift_std=0.4, drift_tau=10.0):
        self.rng = rng
        self.moorings = np.array(moorings, dtype=float)
        nb = len(self.moorings)
        self.drift_std, self.drift_tau = drift_std, drift_tau
        self.drift = rng.normal(0.0, drift_std, (nb, 2))
        self.pose = np.zeros(3)
        self.v = 0.0
        self.yaw_rate = 0.0
        self.t = 0.0
        self.speed_scale = speed_scale
        self.max_thrust_speed = MAX_THRUST_SPEED * speed_scale
        self.tau_v, self.tau_r = tau_v, tau_r
        self.gyro_bias, self.gyro_noise = gyro_bias, gyro_noise
        self.range_std, self.nlos_prob = range_std, nlos_prob
        self.range_hz, self.dropout = range_hz, dropout
        tag_bias = rng.normal(0.0, range_bias_device_std, 2)        # [port, starboard]
        anchor_bias = rng.normal(0.0, range_bias_device_std, nb)
        self.pair_bias = range_bias_common + tag_bias[:, None] + anchor_bias[None, :]
        self.next_range_t = rng.uniform(0.0, 1.0 / range_hz, (2, nb))

    @property
    def buoys(self):
        return self.moorings + self.drift

    def read_gyro(self):
        return self.yaw_rate + self.gyro_bias + self.rng.normal(0.0, self.gyro_noise)

    def step(self, port_pwr, stbd_pwr, dt):
        """Advance dt; return the UWB ranges [(side, buoy_idx, range)] measured during it."""
        v_p, v_s = port_pwr * self.max_thrust_speed, stbd_pwr * self.max_thrust_speed
        v_cmd = 0.5 * (v_p + v_s)
        r_cmd = (v_s - v_p) / THRUSTER_SPACING
        self.v += (v_cmd - self.v) * min(1.0, dt / self.tau_v)
        self.yaw_rate += (r_cmd - self.yaw_rate) * min(1.0, dt / self.tau_r)
        x, y, psi = self.pose
        self.pose = np.array([x + self.v * np.cos(psi) * dt,
                              y + self.v * np.sin(psi) * dt,
                              wrap_angle(psi + self.yaw_rate * dt)])
        a = dt / self.drift_tau
        self.drift += -a * self.drift + self.drift_std * np.sqrt(2 * a) * self.rng.normal(size=self.drift.shape)
        self.t += dt
        return self._ranges_due()

    def _ranges_due(self):
        out = []
        rel = global_to_boat(self.buoys, self.pose)
        for ti, side in enumerate((+1, -1)):
            antenna = np.array([0.0, side * ANTENNA_BASELINE / 2])
            for j in range(len(rel)):
                while self.next_range_t[ti, j] <= self.t:
                    self.next_range_t[ti, j] += self.rng.uniform(0.7, 1.3) / self.range_hz
                    if self.rng.random() < self.dropout:
                        continue
                    r = np.linalg.norm(rel[j] - antenna) + self.pair_bias[ti, j]
                    r += self.rng.normal(0.0, self.range_std)
                    if self.rng.random() < self.nlos_prob:
                        r += self.rng.uniform(0.3, 2.0)
                    out.append((side, j, max(0.1, r)))
        self.rng.shuffle(out)
        return out


def random_layout(rng, n=N_BUOYS, spacing=BUOY_SPACING):
    """
    Buoys roughly in a line, with the boat at the origin pointing roughly at buoy 1.
    The buoy line itself may be angled up to +/-20 deg from the boat's heading.
    """
    d1 = rng.uniform(4.0, 7.0)
    beta = rng.normal(0.0, np.radians(4.0))                       # aim error at buoy 1
    phi = beta + rng.uniform(-np.radians(20.0), np.radians(20.0))  # buoy line direction
    b1 = d1 * np.array([np.cos(beta), np.sin(beta)])
    u = np.array([np.cos(phi), np.sin(phi)])
    jitter = rng.normal(0.0, 0.3, (n, 2))
    jitter[0] = 0.0
    return np.array([b1 + j * spacing * u for j in range(n)]) + jitter


# ==============================================================================
# 5. RUN LOOP
# ==============================================================================

def run_once(seed, mode="slam", layout=None, world_kwargs=None, max_time=150.0, record=False):
    """
    mode="slam":  buoys unknown, estimated by the EKF (the real problem).
    mode="truth": planner sees the true pose and buoys (perfect-localisation baseline).
    """
    rng = np.random.default_rng(seed)
    moorings = random_layout(rng) if layout is None else np.asarray(layout, dtype=float)
    wk = dict(speed_scale=rng.uniform(0.85, 1.15), gyro_bias=rng.normal(0.0, np.radians(1.0)))
    wk.update(world_kwargs or {})
    world = World(rng, moorings, **wk)
    nb = len(moorings)

    # 1. Warm-up: the boat holds still, pointing at buoy 1, logging ranges and gyro.
    warm_ranges, warm_gyro = [], []
    for _ in range(int(round(WARMUP_S / DT))):
        warm_ranges += world.step(0.0, 0.0, DT)
        warm_gyro.append(world.read_gyro())
    ekf = init_ekf_from_warmup(warm_ranges, warm_gyro, nb) if mode == "slam" else None

    tracker = CourseTracker(nb)
    ctrl = PurePursuitPIDController()
    speed_est = SpeedEstimator()
    gyro = world.read_gyro()
    pending = []
    closest = np.full(nb, np.inf)
    closest_y = np.zeros(nb)
    log = {k: [] for k in ("t", "pose", "est", "buoys", "est_buoys", "pos_std", "k", "bg")}

    for _ in range(int(round(max_time / DT))):
        # Localisation: fuse the ranges that arrived during the last step.
        if ekf is not None:
            for side, j, r in pending:
                ekf.update(side, j, r)
            pose_est, buoys_est = ekf.pose, ekf.buoys
        else:
            pose_est, buoys_est = world.pose.copy(), world.buoys
        rel = global_to_boat(buoys_est, pose_est)
        tracker.update(rel)

        rel_true = global_to_boat(world.buoys, world.pose)        # scoring only
        d = np.linalg.norm(rel_true, axis=1)
        closer = d < closest
        closest[closer] = d[closer]
        closest_y[closer] = rel_true[closer, 1]

        if record:
            log["t"].append(world.t)
            log["pose"].append(world.pose.copy())
            log["est"].append(pose_est)
            log["buoys"].append(world.buoys)
            log["est_buoys"].append(buoys_est)
            if ekf is not None:
                log["pos_std"].append(np.sqrt(ekf.P[IX, IX] + ekf.P[IY, IY]))
                log["k"].append(ekf.x[IK])
                log["bg"].append(ekf.x[IBG])

        if tracker.finished:
            break

        idxs = tracker.window()
        path = plan_path(rel, idxs, [tracker.side(j) for j in idxs])
        yaw_rate = gyro - (ekf.x[IBG] if ekf is not None else 0.0)
        u = ctrl.compute(path, yaw_rate, DT)
        port, stbd = allocate_thruster_power(u, BASE_THROTTLE)

        pending = world.step(port, stbd, DT)
        v_model = speed_est.update(port, stbd, DT)
        gyro = world.read_gyro()
        if ekf is not None:
            ekf.predict(v_model, gyro, DT)

    passed_side = -np.sign(closest_y)
    want = np.array([tracker.side(j) for j in range(nb)])
    wrong = [j + 1 for j in range(nb) if passed_side[j] != want[j]]
    hits = [j + 1 for j in range(nb) if closest[j] < MIN_CLEARANCE]
    out = dict(seed=seed, mode=mode, finished=tracker.finished, wrong_side=wrong, hits=hits,
               clearance=closest.min(), time=world.t - WARMUP_S, moorings=moorings,
               speed_scale=world.speed_scale, gyro_bias=world.gyro_bias)
    out["success"] = out["finished"] and not wrong and not hits
    if ekf is not None:
        # Error of the buoys as seen from the boat: this is what steering depends on.
        # The global pose error can be larger, since the whole frame can drift as one.
        rel_err = np.linalg.norm(global_to_boat(ekf.buoys, ekf.pose)
                                 - global_to_boat(world.buoys, world.pose), axis=1)
        out.update(rel_buoy_err=rel_err,
                   pos_err=np.linalg.norm(ekf.x[:2] - world.pose[:2]),
                   heading_err=abs(wrap_angle(ekf.x[ITH] - world.pose[2])),
                   buoy_err=np.linalg.norm(ekf.buoys - world.buoys, axis=1),
                   k_est=ekf.x[IK], bg_est=ekf.x[IBG],
                   n_rejected=ekf.n_rejected, n_recoveries=ekf.n_recoveries)
    if record:
        out["log"] = {k: np.array(v) for k, v in log.items()}
    return out


# ==============================================================================
# 6. REPORTING
# ==============================================================================

def monte_carlo(runs, seed0, world_kwargs=None):
    for mode in ("truth", "slam"):
        res = [run_once(seed0 + i, mode, world_kwargs=world_kwargs) for i in range(runs)]
        n_ok = sum(r["success"] for r in res)
        print(f"\n== {mode.upper()} ({'true pose + buoys' if mode == 'truth' else 'unknown buoys, EKF-SLAM'}) ==")
        print(f"  success: {n_ok}/{runs} ({100.0 * n_ok / runs:.0f} %)")
        print(f"  not finished: {sum(not r['finished'] for r in res)}   "
              f"wrong side: {sum(bool(r['wrong_side']) for r in res)}   "
              f"hit (< {MIN_CLEARANCE} m): {sum(bool(r['hits']) for r in res)}")
        clear = np.array([r["clearance"] for r in res])
        print(f"  min clearance: median {np.median(clear):.2f} m, worst {clear.min():.2f} m")
        if mode == "slam":
            re = np.concatenate([r["rel_buoy_err"] for r in res])
            print(f"  final buoy error as seen from the boat: median {np.median(re):.2f} m, worst {re.max():.2f} m")
            pe = np.array([r["pos_err"] for r in res])
            he = np.degrees([r["heading_err"] for r in res])
            be = np.concatenate([r["buoy_err"] for r in res])
            ke = np.array([abs(r["k_est"] - r["speed_scale"]) for r in res])
            ge = np.degrees([abs(r["bg_est"] - r["gyro_bias"]) for r in res])
            print(f"  final global pose error: median {np.median(pe):.2f} m / {np.median(he):.1f} deg, "
                  f"worst {pe.max():.2f} m / {he.max():.1f} deg")
            print(f"  final global buoy error: median {np.median(be):.2f} m, worst {be.max():.2f} m")
            print(f"  speed-scale error: median {np.median(ke):.3f}   gyro-bias error: median {np.median(ge):.2f} deg/s")
            print(f"  ranges rejected per run: {np.mean([r['n_rejected'] for r in res]):.1f}   "
                  f"gate recoveries: {sum(r['n_recoveries'] for r in res)}")
        failed = [r["seed"] for r in res if not r["success"]]
        if failed:
            print(f"  failed seeds: {failed[:20]}{' ...' if len(failed) > 20 else ''}")


def plot_run(out):
    import matplotlib.pyplot as plt

    L = out["log"]
    pose, est = L["pose"], L["est"]
    tb, eb = L["buoys"], L["est_buoys"]
    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(10, 11),
                                        gridspec_kw=dict(height_ratios=[2.2, 1, 1]))
    ax1.plot(pose[:, 0], pose[:, 1], "g", lw=1.5, label="boat (true)")
    ax1.plot(est[:, 0], est[:, 1], "m:", lw=1.5, label="boat (EKF)")
    for j in range(tb.shape[1]):
        ax1.plot(tb[:, j, 0], tb[:, j, 1], "r-", lw=1, alpha=0.6)
        ax1.plot(eb[:, j, 0], eb[:, j, 1], "m-", lw=0.8, alpha=0.4)
        ax1.plot(*tb[-1, j], "ro", ms=8, label="buoy (true)" if j == 0 else None)
        ax1.plot(*eb[-1, j], "mx", ms=10, mew=2, label="buoy (EKF)" if j == 0 else None)
        ax1.plot(*out["moorings"][j], "k+", ms=8, label="mooring" if j == 0 else None)
        ax1.annotate(f"{j + 1}", tb[-1, j], textcoords="offset points", xytext=(6, 6))
    status = "SUCCESS" if out["success"] else (
        f"FAIL (finished={out['finished']}, wrong side={out['wrong_side']}, hits={out['hits']})")
    ax1.set_title(f"seed {out['seed']}: {status}  |  min clearance {out['clearance']:.2f} m", fontsize=10)
    ax1.set_aspect("equal", adjustable="datalim")
    ax1.grid(True)
    ax1.legend(loc="best", fontsize=8)

    t = L["t"] - WARMUP_S
    err = np.linalg.norm(est[:, :2] - pose[:, :2], axis=1)
    ax2.plot(t, err, "m", label="position error")
    ax2.plot(t, 2 * L["pos_std"], "k--", lw=1, label="EKF 2-sigma")
    ax2.set_ylabel("m")
    ax2.grid(True)
    ax2.legend(fontsize=8)

    ax3.plot(t, L["k"], "b", label="speed scale (EKF)")
    ax3.axhline(out["speed_scale"], color="b", ls="--", lw=1, label="speed scale (true)")
    ax3b = ax3.twinx()
    ax3b.plot(t, np.degrees(L["bg"]), "r", label="gyro bias (EKF)")
    ax3b.axhline(np.degrees(out["gyro_bias"]), color="r", ls="--", lw=1, label="gyro bias (true)")
    ax3.set_ylabel("speed scale")
    ax3b.set_ylabel("gyro bias (deg/s)")
    ax3.set_xlabel("time since start of run (s)")
    ax3.grid(True)
    ax3.legend(loc="upper left", fontsize=8)
    ax3b.legend(loc="upper right", fontsize=8)
    plt.tight_layout()
    plt.show()


# ==============================================================================
# 7. SELF-TEST
# ==============================================================================

def check_jacobians(n_trials=200, eps=1e-6, seed=1):
    """Compare the analytic range and motion Jacobians against central finite differences."""
    rng = np.random.default_rng(seed)
    ekf = SlamEKF(np.zeros((N_BUOYS, 2)), np.ones((N_BUOYS, 2)), 0.0, 0.01)
    worst_h = worst_f = 0.0
    for _ in range(n_trials):
        x = rng.uniform(-10, 10, ekf.n)
        x[ITH] = rng.uniform(-3.0, 3.0)
        x[IK] = rng.uniform(0.7, 1.3)
        x[IBG] = rng.normal(0.0, 0.05)
        E = np.eye(ekf.n)
        for side in (+1, -1):
            for j in range(N_BUOYS):
                _, H = ekf.range_model(side, j, x)
                H_num = np.array([(ekf.range_model(side, j, x + eps * e)[0]
                                   - ekf.range_model(side, j, x - eps * e)[0]) / (2 * eps) for e in E])
                worst_h = max(worst_h, np.abs(H - H_num).max())
        v_m, g = rng.uniform(0, 3), rng.normal(0, 0.5)
        _, F = SlamEKF.motion(x, v_m, g, DT)
        cols = []
        for e in E:
            a, _ = SlamEKF.motion(x + eps * e, v_m, g, DT)
            b, _ = SlamEKF.motion(x - eps * e, v_m, g, DT)
            diff = a - b
            diff[ITH] = wrap_angle(diff[ITH])
            cols.append(diff / (2 * eps))
        worst_f = max(worst_f, np.abs(F - np.array(cols).T).max())
    ok = worst_h < 1e-6 and worst_f < 1e-6
    print(f"Range Jacobian:  max |analytic - numeric| = {worst_h:.2e}")
    print(f"Motion Jacobian: max |analytic - numeric| = {worst_f:.2e}")
    print("PASS" if ok else "FAIL")
    return ok


# ==============================================================================
# 8. MAIN
# ==============================================================================

if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--runs", type=int, default=50, help="Monte Carlo runs (default 50)")
    ap.add_argument("--seed", type=int, default=0, help="first seed / seed for --plot")
    ap.add_argument("--plot", action="store_true", help="plot a single SLAM run (needs a display)")
    ap.add_argument("--range-hz", type=float, default=3.0, help="ranges per second per antenna/buoy pair")
    ap.add_argument("--range-std", type=float, default=0.10, help="UWB range noise std (m)")
    ap.add_argument("--nlos", type=float, default=0.05, help="probability a range is NLOS")
    ap.add_argument("--drift", type=float, default=0.4, help="buoy drift std around the mooring (m)")
    ap.add_argument("--selftest", action="store_true", help="check the EKF Jacobians numerically")
    args = ap.parse_args()

    if args.selftest:
        raise SystemExit(0 if check_jacobians() else 1)

    wk = dict(range_hz=args.range_hz, range_std=args.range_std, nlos_prob=args.nlos, drift_std=args.drift)
    if args.plot:
        plot_run(run_once(args.seed, "slam", world_kwargs=wk, record=True))
    else:
        monte_carlo(args.runs, args.seed, wk)
