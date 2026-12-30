# Design and implementation challenges
1. **No trustworthy raw covariance.** The odometry and IMU covariances are zero or only grow with time, so confidence is built from health states.
2. **Frames differ.** local and enu are rotated against each other, so comparing x/y directly gives false faults. Checks use speed and height change instead.
3. **Very different rates** (297 Hz IMU to 0.6 Hz GPS with long gaps) need per-stream timeouts.
4. **LiDAR is out of range for most of the flight.** It must not drag the system into DEGRADED.
5. **Blaming the right IMU** with only two needs a reference. IMU 2 is used, which is a stated assumption.
6. **Shock vs corrupted data vs manoeuvre.** Only short jolts followed by a lasting tilt step count as an extrinsic shift.
7. **GPS vs drifting odometry.** An absolute comparison would reject good GPS as drift accumulates, so the offset is tracked slowly.
8. **Flicker.** Probation per sensor plus a system-level recovery delay.
