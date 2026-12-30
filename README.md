# UAV Odometry & Health Supervisor (ROS1 Noetic, Python)

## Run
Native ROS Noetic:

    ./setup.sh
    ./run.sh /path/to/supervisor.bag            # log: /tmp/supervisor_log.jsonl

Other hosts (e.g. Ubuntu 22.04), using Docker:

    docker build -t uav-supervisor .
    mkdir -p out
    docker run --rm -v /path/to/supervisor.bag:/data/supervisor.bag:ro -v "$PWD/out:/out" \
      uav-supervisor ./run.sh /data/supervisor.bag /out/supervisor_log.jsonl

Without a bag argument `./run.sh` starts only the node (play with `--clock`). The node never subscribes to `/ground_truth/*`.

## Architecture

```mermaid
flowchart LR
  S[IMU 1, IMU 2, baro, LiDAR, GPS, odom local, odom enu] --> H[Health: timeout, range, jumps]
  H --> X[Cross-checks: IMU yaw and tilt, odom vs baro, GPS vs enu]
  X --> T[Trust state machine]
  T --> R[Resumption: hysteresis]
  R --> O[status, health, calibration, covariance, gated odom and GPS, JSONL]
```

## Tracking state machine

```mermaid
stateDiagram-v2
  [*] --> INITIALIZING
  INITIALIZING --> TRACKING: IMUs and odometry healthy for 3 s
  TRACKING --> DEGRADED: one critical source bad
  TRACKING --> LOST: both odometries or both IMUs bad
  DEGRADED --> LOST: both odometries or both IMUs bad
  LOST --> DEGRADED: recovered for 3 s
  DEGRADED --> TRACKING: all clean for 3 s
```

Stepping down is immediate. Stepping up needs each sensor clean for `clear_s` (2 s) and then the system clean for `recover_s` (3 s). This prevents flicker.

DEGRADED triggers: one odometry or IMU FAULTY/DEAD, an odometry DEGRADED, baro FAULTY/DEAD, GPS lost after 5 consecutive fixes, or 2 consecutive rejected fixes.

## Detection logic (all values in `config/supervisor.yaml`)
- **Dropout (DEAD):** no message within the per-stream timeout (0.5 s IMU/enu, 1 s local/LiDAR, 1.5 s baro, 6 s GPS).
- **IMU corruption:** more than 20 % of samples in 0.5 s with |a| > 50 m/s^2, |w| > 15 rad/s, a bad quaternion or non-finite values.
- **Heading:** d = wrap(yaw1 - yaw2). A slow offset (20 s time constant) is learned while |d - offset| < 12 deg. Above 12 deg IMU 1 is DEGRADED, above 20 deg FAULTY. IMU 2 is the reference.
- **Extrinsic shift:** a jolt on IMU 1 (|a| > 15 m/s^2, shorter than 1 s) is followed for 8 s. A roll/pitch step over 2 deg that ends more than 2.5 deg from nominal sets SHIFTED. A later step back clears it.
- **IMU bias:** 30 s average of the gyro difference must stay under 0.05 rad/s.
- **Odometry:** FAULTY if | |dp| - |v| dt | > 3 m or |v| > 20 m/s; DEGRADED if latency > 0.5 s. **odom1 vs odom2:** each is checked against its own velocity and against the baro height change over 5 s (10 m limit), because the two frames are rotated differently and their x/y cannot be compared directly.
- **Baro:** FAULTY if it jumps more than 15 m from its low-pass value.
- **LiDAR:** out of range means DEGRADED (unavailable at cruise height), not a system fault.
- **GPS:** fixes are converted to local metres. The offset `gps - odom_enu` is learned slowly (10 s). A fix more than 15 m from it is rejected. Slow odometry drift is absorbed, jumps are not.

## Covariance
Base variance (position 0.25/0.25/0.40, velocity 0.05/0.05/0.10) times a factor from odom_local health: HEALTHY 1, DEGRADED 4, FAULTY 25, DEAD 100. Vertical is scaled x2 without a healthy baro and x0.8 with LiDAR. In LOST, position variance grows with time squared. Yaw variance comes from the better IMU. Raw sensor covariances are not used.

## Outputs
The six required topics, plus the JSONL log at 10 Hz with immediate TRANSITION lines. `gated_odometry` carries `/odometry/local` with the covariance above.

## Limitations
- Thresholds were tuned on the one provided bag.
- `odom_enu` drifts slowly over the flight. The GPS offset tracking deliberately does not flag this.
- If IMU 2 itself failed in heading, the two-IMU check would blame IMU 1.

> **Ubuntu 22.04 Note:** ROS1 Noetic targets Ubuntu 20.04. On Ubuntu 22.04, build and run using the included `Dockerfile`.
