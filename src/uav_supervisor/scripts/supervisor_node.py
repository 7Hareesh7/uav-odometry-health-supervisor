#!/usr/bin/env python3
import json
import math
import threading
import time

import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix, Range
from std_msgs.msg import String
from sensor_pkg.msg import barometer

from uav_supervisor.core import Supervisor

STEP = 0.02  # evaluation period (50 Hz); heartbeat every 5th step (10 Hz)


class Node:
    def __init__(self):
        self.core = Supervisor(rospy.get_param("~"))
        self.bag_start = rospy.get_param("~bag_start", 1792135352.109237)
        self.log = open(rospy.get_param("~log_path", "/tmp/supervisor_log.jsonl"), "w", encoding="utf-8")
        self.lock = threading.RLock()
        self.next_step = None
        self.next_beat = None
        self.key = None
        self.snap = None
        self.proc_ms = 0.0
        pub = lambda n, m: rospy.Publisher("/supervisor/" + n, m, queue_size=100)
        self.p_status = pub("tracking_status", String)
        self.p_health = pub("sensor_health", String)
        self.p_calib = pub("calibration_state", String)
        self.p_cov = pub("covariance", String)
        self.p_odom = pub("gated_odometry", Odometry)
        self.p_gps = pub("gated_gps", NavSatFix)
        sub = lambda n, m, cb: rospy.Subscriber(n, m, cb, queue_size=2000, tcp_nodelay=True)
        sub("/sensor/imu_1", Imu, lambda m: self.imu("imu_1", m))
        sub("/sensor/imu_2", Imu, lambda m: self.imu("imu_2", m))
        sub("/sensor/baro", barometer, self.baro)
        sub("/sensor/lidar", Range, self.lidar)
        sub("/odometry/local", Odometry, lambda m: self.odom("odom_local", m))
        sub("/odometry/enu", Odometry, lambda m: self.odom("odom_enu", m))
        sub("/degraded/fix", NavSatFix, self.gps)

    def advance(self):
        """Run all evaluation steps due before now. Returns now, or None."""
        now = rospy.get_time()
        if now <= 0:
            return None
        if self.next_step is None or now - self.next_step > 30 or self.next_step - now > 1:
            if now < self.bag_start or now - self.bag_start > 86400:
                self.bag_start = now  # a different bag
            self.next_step = self.next_beat = now
        while self.next_step <= now:
            self.evaluate(self.next_step)
            self.next_step += STEP
        return now

    def evaluate(self, t):
        started = time.perf_counter()
        s = self.snap = self.core.step(t)
        key = (s["tracking_status"], tuple(s["sensor_health"].values()), s["calibration_state"]["overall_status"])
        changed = self.key is not None and key != self.key
        self.key = key
        beat = t >= self.next_beat - 1e-6
        if beat:
            self.next_beat += 0.1
        self.proc_ms = (time.perf_counter() - started) * 1000.0
        if changed:
            self.emit(t, "TRANSITION")
        if beat:
            self.emit(t, "HEARTBEAT")

    def emit(self, t, event):
        s = self.snap
        record = {"stamp": round(t, 6), "rel_t": round(max(0.0, t - self.bag_start), 6), "event_type": event}
        record.update(s)
        record["proc_latency_ms"] = round(self.proc_ms, 4)
        self.log.write(json.dumps(record, allow_nan=False) + "\n")
        self.log.flush()
        self.p_status.publish(s["tracking_status"])
        self.p_health.publish(json.dumps(s["sensor_health"]))
        self.p_calib.publish(json.dumps(s["calibration_state"]))
        self.p_cov.publish(json.dumps(s["covariance"]))

    def imu(self, name, m):
        with self.lock:
            t = self.advance()
            if t:
                q, a, g = m.orientation, m.linear_acceleration, m.angular_velocity
                self.core.on_imu(name, t, [q.x, q.y, q.z, q.w], [a.x, a.y, a.z], [g.x, g.y, g.z])

    def odom(self, name, m):
        with self.lock:
            t = self.advance()
            if not t:
                return
            p, v = m.pose.pose.position, m.twist.twist.linear
            self.core.on_odom(name, t, m.header.stamp.to_sec(), [p.x, p.y, p.z], [v.x, v.y, v.z])
            # forward only a sample that passed its own checks
            ch = self.core.ch[name]
            passed = ch.until <= t or ch.level == "DEGRADED"
            if name == "odom_local" and passed and self.snap and self.snap["gated_odometry_active"]:
                cov = self.snap["covariance"]
                pc, tc = list(m.pose.covariance), list(m.twist.covariance)
                for i in range(3):
                    pc[i * 7], tc[i * 7] = cov["pos_var_xyz"][i], cov["vel_var_xyz"][i]
                pc[35] = cov["yaw_var"]
                m.pose.covariance, m.twist.covariance = pc, tc
                self.p_odom.publish(m)

    def baro(self, m):
        with self.lock:
            t = self.advance()
            if t:
                self.core.on_baro(t, m.altitude)

    def lidar(self, m):
        with self.lock:
            t = self.advance()
            if t:
                self.core.on_lidar(t, m.range, m.min_range, m.max_range)

    def gps(self, m):
        with self.lock:
            t = self.advance()
            if t and self.core.on_gps(t, m.latitude, m.longitude, m.altitude):
                if self.core.ch["gps"].until <= t:
                    self.p_gps.publish(m)

    def spin(self):
        while not rospy.is_shutdown():
            with self.lock:
                self.advance()
            time.sleep(0.01)  # wall clock, so a paused /clock cannot block us


if __name__ == "__main__":
    rospy.init_node("supervisor")
    Node().spin()
