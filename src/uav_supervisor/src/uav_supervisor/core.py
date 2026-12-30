"""Causal supervisor logic. No ROS imports, so it can be tested on its own."""
import math
from collections import deque

NAMES = ("imu_1", "imu_2", "baro", "lidar", "odom_local", "odom_enu", "gps")
RANK = {"HEALTHY": 0, "DEGRADED": 1, "FAULTY": 2, "DEAD": 3}
BAD = ("FAULTY", "DEAD")


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def rpy(q):
    x, y, z, w = q
    r = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    p = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return math.degrees(r), math.degrees(p), math.degrees(yw)


def median(v):
    s = sorted(v)
    return s[len(s) // 2]


def finite(*v):
    return all(math.isfinite(x) for x in v)


class Channel:
    """Health of one stream: faults latch at once, clear only after clear_s."""

    def __init__(self, timeout, clear_s):
        self.timeout, self.clear_s = timeout, clear_s
        self.last = None
        self.state = "DEAD"
        self.level, self.until = "HEALTHY", 0.0

    def fault(self, t, level, hold=None):
        if t >= self.until or RANK[level] >= RANK[self.level]:
            self.level = level
            self.until = max(self.until, t + (self.clear_s if hold is None else hold))

    def update(self, t):
        if self.last is None or t - self.last > self.timeout:
            self.state = "DEAD"
            self.fault(t, "DEGRADED")  # probation after a dropout
        else:
            self.state = self.level if t < self.until else "HEALTHY"
        return self.state


class Supervisor:
    def __init__(self, cfg):
        c = self.c = cfg
        self.ch = {n: Channel(c["timeout"][n], c["clear_s"]) for n in NAMES}
        self.imu = {}                       # latest (t, roll, pitch, yaw, gyro)
        self.garbage = {"imu_1": deque(), "imu_2": deque()}
        self.yaw_off = None
        self.gyro_diff = [0.0, 0.0, 0.0]
        self.tilt = deque(maxlen=300)       # (t, droll, dpitch) at 10 Hz
        self.nominal = None
        self.shifted = False
        self.jolt = None                    # [start, end, tilt_before]
        self.odom = {}                      # latest (t, stamp, pos, vel)
        self.z_hist = {"odom_local": deque(), "odom_enu": deque()}
        self.baro_alt = None
        self.baro_lp = None
        self.gps_base = None
        self.gps_bad = 0
        self.gps_seen = False      # true once GPS has delivered 5 fixes in a row
        self.gps_run = 0
        self.lat0 = None
        self.status = "INITIALIZING"
        self.since_ok = None
        self.since_better = None
        self.last_t = None
        self.lost_at = None

    # ---------- inputs ----------
    def on_imu(self, name, t, q, acc, gyro):
        ch, c = self.ch[name], self.c
        ch.last = t
        ok = finite(*(q + acc + gyro)) and abs(sum(v * v for v in q) - 1) < 0.1
        a = math.sqrt(sum(v * v for v in acc)) if ok else 1e9
        bad = not ok or a > c["acc_max"] or max(abs(v) for v in gyro) > c["gyro_max"]
        w = self.garbage[name]
        w.append((t, bad))
        while w and t - w[0][0] > 0.5:
            w.popleft()
        if len(w) > 5 and sum(b for _, b in w) > c["garbage_frac"] * len(w):
            ch.fault(t, "FAULTY")
        if name == "imu_1" and a > c["jolt_acc"]:
            if self.jolt is None:
                before = [s for s in self.tilt if t - 10 < s[0] < t]
                if before:
                    self.jolt = [t, t, (median([s[1] for s in before]),
                                        median([s[2] for s in before]))]
            else:
                self.jolt[1] = t
        if not bad:
            self.imu[name] = (t,) + rpy(q) + (gyro,)

    def on_odom(self, name, t, stamp, pos, vel):
        ch, c = self.ch[name], self.c
        ch.last = t
        if not finite(*(pos + vel)):
            ch.fault(t, "FAULTY", c["odom_hold"])
            return
        speed = math.sqrt(sum(v * v for v in vel))
        prev = self.odom.get(name)
        if prev and 0 < stamp - prev[1] < 0.5:
            step = math.dist(pos, prev[2])
            if abs(step - speed * (stamp - prev[1])) > c["odom_jump"]:
                ch.fault(t, "FAULTY", c["odom_hold"])
                self.z_hist[name].clear()
        if speed > c["odom_max_speed"]:
            ch.fault(t, "FAULTY")
        if t - stamp > c["odom_max_latency"]:
            ch.fault(t, "DEGRADED")
        self.odom[name] = (t, stamp, pos, vel)

    def on_baro(self, t, alt):
        ch = self.ch["baro"]
        gap = ch.last is None or t - ch.last > ch.timeout
        ch.last = t
        if not finite(alt):
            ch.fault(t, "FAULTY")
            return
        if self.baro_lp is None or (gap and t >= ch.until):
            self.baro_lp = alt
        if abs(alt - self.baro_lp) > self.c["baro_jump"]:
            ch.fault(t, "FAULTY")
        else:
            self.baro_lp += 0.3 * (alt - self.baro_lp)
            self.baro_alt = alt

    def on_lidar(self, t, rng, rmin, rmax):
        ch = self.ch["lidar"]
        ch.last = t
        if not (finite(rng) and rmin <= rng <= rmax):
            ch.fault(t, "DEGRADED")  # out of range: unavailable, not broken

    def on_gps(self, t, lat, lon, alt):
        ch, c = self.ch["gps"], self.c
        dt = None if ch.last is None else t - ch.last
        ch.last = t
        if not finite(lat, lon, alt):
            ch.fault(t, "FAULTY", 4.0)
            return False
        self.gps_run = self.gps_run + 1 if dt is not None and dt <= ch.timeout else 1
        self.gps_seen = self.gps_seen or self.gps_run >= 5
        if self.lat0 is None:
            self.lat0, self.lon0 = lat, lon
        enu = self.odom.get("odom_enu")
        if not enu or t - enu[0] > 0.5 or self.ch["odom_enu"].state in BAD:
            return True  # nothing trustworthy to compare with
        east = (lon - self.lon0) * 111320.0 * math.cos(math.radians(self.lat0))
        north = (lat - self.lat0) * 111320.0
        r = (east - enu[2][0], north - enu[2][1])
        if self.gps_base is None:
            self.gps_base = r
        if math.dist(r, self.gps_base) > c["gps_innov"]:
            self.gps_bad += 1
            ch.fault(t, "FAULTY", 4.0)
            if self.gps_bad > 20:           # persistent new offset: re-learn
                self.gps_base, self.gps_bad = r, 0
            return False
        self.gps_bad = 0
        k = min(1.0, (dt or 1.0) / c["gps_tau"])
        self.gps_base = tuple(b + k * (v - b) for b, v in zip(self.gps_base, r))
        return True

    # ---------- evaluation ----------
    def _imu_cross_check(self, t, dt):
        c = self.c
        a, b = self.imu.get("imu_1"), self.imu.get("imu_2")
        if not a or not b or t - a[0] > 0.1 or t - b[0] > 0.1:
            return
        if self.ch["imu_2"].state in BAD or t < self.ch["imu_1"].until and self.ch["imu_1"].level == "FAULTY" and self._garbage(t):
            return
        d = wrap(a[3] - b[3])
        if self.yaw_off is None:
            self.yaw_off = d
        dev = wrap(d - self.yaw_off)
        if abs(dev) > c["yaw_faulty"]:
            self.ch["imu_1"].fault(t, "FAULTY")
        elif abs(dev) > c["yaw_degraded"]:
            self.ch["imu_1"].fault(t, "DEGRADED")
        else:
            self.yaw_off = wrap(self.yaw_off + min(1.0, dt / c["yaw_tau"]) * dev)
        k = min(1.0, dt / 30.0)
        self.gyro_diff = [g + k * ((x - y) - g) for g, x, y in zip(self.gyro_diff, a[4], b[4])]
        if not self.tilt or t - self.tilt[-1][0] >= 0.1:
            self.tilt.append((t, a[1] - b[1], a[2] - b[2]))

    def _garbage(self, t):
        w = self.garbage["imu_1"]
        return bool(w) and sum(x for _, x in w) > self.c["garbage_frac"] * len(w)

    def _extrinsics(self, t):
        c = self.c
        if self.nominal is None and self.status == "TRACKING" and len(self.tilt) > 100:
            self.nominal = (median([s[1] for s in self.tilt]), median([s[2] for s in self.tilt]))
        if not self.jolt or t - self.jolt[1] < 8.0:
            return
        start, end, before = self.jolt
        if self.ch["imu_1"].state in BAD:
            if t - end > 30:
                self.jolt = None
            return
        self.jolt = None
        after = [s for s in self.tilt if s[0] > end + 2]
        if end - start > 1.0 or self.nominal is None or len(after) < 20:
            return  # long bursts are bad data, not a physical shock
        now = (median([s[1] for s in after]), median([s[2] for s in after]))
        if math.dist(now, before) > c["shift_step"]:
            away = math.dist(now, self.nominal)
            self.shifted = away > c["shift_min"] and away > math.dist(before, self.nominal) if not self.shifted else away > 3.2

    def _z_check(self, t):
        if self.baro_alt is None or self.ch["baro"].state != "HEALTHY":
            for h in self.z_hist.values():
                h.clear()
            return
        for name, hist in self.z_hist.items():
            o = self.odom.get(name)
            if not o or t - o[0] > 0.5:
                hist.clear()
                continue
            if not hist or t - hist[-1][0] >= 0.5:
                hist.append((t, o[2][2], self.baro_alt))
            while t - hist[0][0] > 5.0:
                hist.popleft()
            dz = (o[2][2] - hist[0][1]) - (self.baro_alt - hist[0][2])
            if abs(dz) > self.c["z_disagree"]:
                self.ch[name].fault(t, "DEGRADED")

    def _tracking(self, t, h):
        c = self.c
        odom_bad = [h["odom_local"] in BAD, h["odom_enu"] in BAD]
        imu_bad = [h["imu_1"] in BAD, h["imu_2"] in BAD]
        core = ("imu_1", "imu_2", "odom_local", "odom_enu")
        if self.status == "INITIALIZING":
            if all(h[n] == "HEALTHY" for n in core):
                self.since_ok = self.since_ok or t
                if t - self.since_ok >= c["init_s"]:
                    self.status = "TRACKING"
            else:
                self.since_ok = None
            return
        if all(odom_bad) or all(imu_bad):
            want = "LOST"
        elif (any(odom_bad) or any(imu_bad) or h["baro"] in BAD
              or h["odom_local"] == "DEGRADED" or h["odom_enu"] == "DEGRADED"
              or (self.gps_seen and h["gps"] == "DEAD") or self.gps_bad >= 2):
            want = "DEGRADED"
        else:
            want = "TRACKING"
        order = {"TRACKING": 0, "DEGRADED": 1, "LOST": 2}
        if order[want] > order[self.status]:
            self.status, self.since_better = want, None
        elif order[want] < order[self.status]:
            self.since_better = self.since_better or t
            if t - self.since_better >= c["recover_s"]:
                self.status = "DEGRADED" if self.status == "LOST" else "TRACKING"
                self.since_better = None
        else:
            self.since_better = None

    def _covariance(self, t, h):
        factor = {"HEALTHY": 1.0, "DEGRADED": 4.0, "FAULTY": 25.0, "DEAD": 100.0}
        pos = factor[h["odom_local"]]
        if self.status == "LOST":
            self.lost_at = self.lost_at or t
            pos = 100.0 + (t - self.lost_at) ** 2
        else:
            self.lost_at = None
        z = pos * (1.0 if h["baro"] == "HEALTHY" else 2.0) * (0.8 if h["lidar"] == "HEALTHY" else 1.0)
        yaw = 0.01 * min(factor[h["imu_1"]], factor[h["imu_2"]]) * (1 if h["imu_1"] == "HEALTHY" else 4)
        return {"pos_var_xyz": [round(0.25 * pos, 4), round(0.25 * pos, 4), round(0.40 * z, 4)],
                "vel_var_xyz": [round(0.05 * pos, 4), round(0.05 * pos, 4), round(0.10 * z, 4)],
                "yaw_var": round(yaw, 4)}

    def step(self, t):
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        for ch in self.ch.values():
            ch.update(t)
        self._imu_cross_check(t, dt)
        self._z_check(t)
        h = {n: self.ch[n].update(t) for n in NAMES}
        self._tracking(t, h)
        self._extrinsics(t)
        bias_ok = math.sqrt(sum(g * g for g in self.gyro_diff)) < self.c["bias_max"]
        overall = ("SHIFTED" if self.shifted else
                   "DEGRADED" if not bias_ok or h["imu_1"] in BAD or h["imu_2"] in BAD else "NOMINAL")
        return {
            "tracking_status": self.status,
            "sensor_health": h,
            "calibration_state": {"imu_1_extrinsic_shifted": bool(self.shifted),
                                  "imu_bias_healthy": bool(bias_ok), "overall_status": overall},
            "covariance": self._covariance(t, h),
            "gated_odometry_active": self.status in ("TRACKING", "DEGRADED") and h["odom_local"] in ("HEALTHY", "DEGRADED"),
            "gated_gps_active": h["gps"] == "HEALTHY",
        }
