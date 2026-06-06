# STACK — Technology & Library Recommendations
_Research date: 2026-06-05_

## Summary

The standard 2025 ROS2 Kilted autonomous-navigation stack is `nav2` + `slam_toolbox` + `robot_localization` (EKF), all available as Kilted binaries on Ubuntu 24.04 (Noble). For *this* robot, the dominant finding is a **localization gap**: with a single ultrasonic beam at 0°, neither slam_toolbox scan-matching nor AMCL can correct odometry drift, so Nav2 navigation against a saved map degenerates to **dead-reckoning with `map→odom ≈ identity`**. The two concrete changes "beyond what's implemented" are (1) populating odometry **twist** (Nav2 requires velocity in `nav_msgs/Odometry`) and (2) replacing the firmware's **bang-bang motion enum with a velocity-setpoint command** so Nav2's continuous `cmd_vel` is actually tracked. Do **not** adopt `ros2_control`/`diff_drive_controller` — motor control lives on the ATmega; the custom serial bridge is the correct host-side architecture.

## ROS2 Kilted Compatibility

| Component | Package (apt) | Kilted status | Confidence |
|-----------|---------------|---------------|------------|
| Nav2 metapackage | `ros-kilted-navigation2`, `ros-kilted-nav2-bringup` | Released into Kilted 2025-06-02; binaries for Noble | HIGH |
| slam_toolbox | `ros-kilted-slam-toolbox` | Available (already in use) | HIGH |
| robot_localization (EKF) | `ros-kilted-robot-localization` | Follows standard `ros-<distro>-robot-localization` naming; verify with `apt-cache show` before relying on it | MEDIUM |
| AMCL | `ros-kilted-nav2-amcl` (in navigation2) | Available — but **not usable** here (see Nav2 section) | HIGH |
| robot_state_publisher | `ros-kilted-robot-state-publisher` | Available (already in use) | HIGH |

**Kilted release context:** Kilted Kaiju reached GA 2025-05-23; it is a **non-LTS, ~1.5-year** release (EOL ~Dec 2026). Targets Ubuntu 24.04 (Noble). Note the project CLAUDE.md describes Ubuntu 25.04 / Python 3.13, but the Docker image was downgraded to Ubuntu 24.04 / Python 3.12 — **24.04 is correct for Kilted binaries**; do not run on 25.04 expecting apt binaries.

**Verification step before milestone:** `apt-cache show ros-kilted-robot-localization ros-kilted-navigation2` on the target image to confirm availability rather than building from source.

## Nav2 Stack Requirements

Install: `ros-kilted-navigation2 ros-kilted-nav2-bringup`.

**Required inputs Nav2 expects from this system:**
1. **TF chain** `map → odom → base_link → sensors` (see TF section).
2. **`nav_msgs/Odometry` on a topic, with velocity populated** — Nav2 controllers read `twist.twist` for the current velocity estimate. The current bridge leaves twist at zero (`serial_bridge_node.py` only fills pose). **This is a Nav2 blocker — must be fixed.**
3. A **costmap sensor source** — `nav2_costmaps` consumes the `LaserScan`. The single-beam scan can mark obstacles directly ahead but provides almost no lateral coverage; obstacle avoidance (NAV2-03) will be weak by construction.

**Recommended Nav2 plugin choices for a small differential-drive indoor robot:**

| Slot | Recommend | Why | Avoid |
|------|-----------|-----|-------|
| Controller | **Regulated Pure Pursuit (RPP)** | Robust on diff-drive, few tunables, tolerant of mediocre localization; good first choice for a learning platform | DWB (heavy tuning); MPPI (compute-heavy, overkill) |
| Planner | **NavFn** (or Smac 2D) | Simple grid A*/Dijkstra, fine for small floor plans | Smac Hybrid-A* / Lattice (for car-like, unnecessary) |
| Smoother | Simple Smoother (optional) | Smooths NavFn output | — |
| Behavior tree | `navigate_to_pose` default BT | Matches NAV2-02 (single goal pose) | — |

### The localization problem (central finding — read before committing the Nav2 plan)

The standard "navigate a saved map" answer is **AMCL** (`map→odom` correction). **AMCL cannot run on this robot.** Nav2's AMCL likelihood-field-prob sensor model returns failure when `max_beams < 2` (verified in `nav2_amcl` source `likelihood_field_model_prob.cpp`). A single beam at 0° cannot drive any AMCL sensor model.

slam_toolbox in localization mode is the other option, but the existing config has `use_scan_matching: false` and `do_loop_closing: false` (correct for single-beam mapping) — which means slam_toolbox also produces **no `map→odom` correction**: the transform is effectively identity.

**Consequence:** During autonomous navigation, **nothing corrects odometry drift.** `map→odom` is ~identity and the robot localizes purely by dead-reckoning over the static map. On a self-balancing platform with 20-CPR single-channel encoders and wheel slip, drift is unbounded over a run. NAV2-01/02 are achievable as a *demo over short distances*; NAV2-03 (obstacle avoidance) is fundamentally limited by the single forward beam. **State this limitation in the roadmap — do not promise map-relative accuracy.** Mitigations: keep goals short-range, drive slowly, fuse IMU yaw via EKF to slow heading drift (helps, does not fix).

## TF2 Chain for Nav2

```
map ──(provider)──> odom ──(serial_bridge / EKF)──> base_link ──(robot_state_publisher, static)──> imu_link, ultrasonic_link, wheels
```

| Transform | Who publishes it | Status in this project |
|-----------|------------------|------------------------|
| `map → odom` | slam_toolbox (mapping) / AMCL (nav) | slam_toolbox publishes it but **≈ identity** (scan-matching off); AMCL unusable. **Gap.** |
| `odom → base_link` | `serial_bridge_node` TF broadcaster, **OR** `robot_localization` EKF if added | Currently published by serial_bridge (dead-reckoning). If EKF added, **EKF must own this and serial_bridge must stop broadcasting it** — two publishers of the same edge corrupts TF. |
| `base_link → imu_link / ultrasonic_link / wheels` | `robot_state_publisher` from URDF (static) | Provided by `tumbller_description`. Confirm all sensor frames present. |

**REP-105 / REP-103 compliance:** frame names (`map`, `odom`, `base_link`) and right-handed axes (x-forward, y-left, z-up) are already correct. Keep `base_link` strictly **planar** for the nav stack. Note: `sim_bridge_node.py` (uncommitted) adds **pitch to `odom→base_link`** for visualization — this breaks the 2D assumption of slam_toolbox/Nav2 and must not be used for SLAM/nav runs (flagged in codebase CONCERNS).

**Publish rates:** keep `odom→base_link` at the 20 Hz sensor cadence; `transform_timeout` in slam config is 0.5 s which tolerates BT jitter. Static transforms publish once via `robot_state_publisher`.

## IMU Requirements for Nav2

Nav2 itself does not consume IMU directly; `robot_localization` (EKF) does. Requirements when fusing:

- **`frame_id`** must be a real, static-TF-connected frame (`imu_link`) — already set. HIGH.
- **Covariance** must be non-zero and realistic; a leading `-1` in `orientation_covariance[0]` means "no orientation." The bridge sets finite covariances — acceptable.
- **Orientation caveat (critical):** the published `imu.orientation` encodes the **balance tilt-about-X (pitch)**, derived from the Kalman *balance* angle — it is **not heading/yaw**. A 2D nav EKF wants yaw. **Do not feed this orientation quaternion into robot_localization as orientation.** Instead fuse **`angular_velocity.z` (yaw rate, `gz`)** and set `two_d_mode: true`. The yaw-rate path slows heading drift; the pitch quaternion is balance telemetry only.
- **Units** are already SI-correct: accel scaled by 9.80665/16384 LSB/g, gyro by π/180 over 131 LSB/°/s. HIGH.
- **MPU6050 yaw drift:** raw integrated `gz` drifts (no magnetometer). EKF reduces but cannot eliminate; another reason map-relative accuracy is limited.

## Odometry Requirements for Nav2

- **Velocity is mandatory.** Nav2 controllers read `twist.twist.linear.x` / `twist.twist.angular.z`. Bridge currently publishes **zero twist** → **must populate** `linear.x = delta_s/dt` and `angular.z = delta_theta/dt` (compute `dt` from frame timestamps). HIGH-confidence blocker.
- **Covariance honesty:** current `pose.covariance` is optimistic (1e-3 on x/y). For a slipping self-balancing robot this **understates** uncertainty and will make an EKF over-trust wheel odometry. Raise translational/yaw variance to reflect slip; if EKF is added, tune so IMU yaw is trusted over encoder yaw.
- **Self-balancing coupling (cross-cutting risk):** the body rocks to balance. 20-CPR single-channel encoders with direction inferred from last motor command (per CONCERNS) capture some of this rocking as phantom translation, and degrade direction accuracy on command reversals. This corrupts both odometry and any EKF built on it.
- **Pitfall:** `odom` pose must be continuous and smooth (no jumps). The first-frame seeding guard in the bridge is correct. On BT reconnect, the cumulative encoder counts will jump — reconnect logic must re-seed `_enc_left_prev`/`_enc_right_prev` (see BT section) or odometry teleports.

**Recommended addition:** `ros-kilted-robot-localization` `ekf_node` in `two_d_mode: true`, fusing wheel odom (x vel, yaw vel) + IMU (`gz` yaw rate). It publishes `odometry/filtered` and owns `odom→base_link`. Net benefit on this platform is *smoothing and slower yaw drift*, not drift elimination — recommend it, but set expectations accordingly.

## BT Serial Reliability

HC-05 at 115200 over RFCOMM is a lossy, reorder-free byte stream — COBS framing (0x00 delimiter) already makes the protocol self-synchronizing, which is the right base. Gaps to close:

| Pattern | Current state | Recommendation |
|---------|---------------|----------------|
| **Reconnect** | Reader thread `break`s on `SerialException` and never recovers | Wrap reader in a supervised loop: on exception, close port, sleep with backoff, reopen, **clear `_rx_buf`**, and **reset `_enc_*_prev` to `None`** so odometry re-seeds instead of teleporting |
| **Frame loss** | COBS resyncs on next 0x00; checksum drops corrupt frames (good) | Keep BEST_EFFORT QoS on high-rate topics (already set) — correct for sensor streams; never RELIABLE for 20 Hz |
| **Stale data** | Heartbeat parsed but not watchdogged | Use 1 Hz HEARTBEAT as a liveness watchdog; if missed N times, publish a diagnostic / stop cmd so Nav2 doesn't drive blind on stale odometry |
| **cmd_vel over BT** | Bang-bang modes (see below) | Rate-limit/coalesce outbound commands; a 20 Hz Nav2 cmd_vel stream can saturate the shared BT UART that also carries 20 Hz sensor data — cap outbound to e.g. 10 Hz |
| **Bandwidth budget** | 40-byte SENSOR_DATA @ 20 Hz ≈ 6.4 kbit/s + framing; well under 115200, but BT latency spikes | Keep payloads lean; do not add topics to the wire without re-checking budget |

**Library:** keep `pyserial`. Do not switch to `ros2_control` hardware interfaces over serial — adds a heavy abstraction for no benefit on a non-`ros2_control` motor stack.

## What to Keep / What to Change

### Keep
- **Custom `serial_bridge_node` (pyserial + COBS)** — correct architecture; motor control is on the ATmega, so host-side `ros2_control` is the wrong tool.
- **slam_toolbox single-beam config** (`use_scan_matching: false`, `do_loop_closing: false`) — correct for mapping; understand it disables nav-time correction.
- **CycloneDDS, BEST_EFFORT QoS on sensor topics, first-frame odom seeding, midpoint odometry integration** — all sound.
- **Existing TF frames / URDF** from `tumbller_description`.

### Change / Add (in rough priority order)
1. **Populate odometry twist** (`linear.x`, `angular.z` from per-frame deltas). *Nav2 blocker.* — bridge change.
2. **New `CMD_VELOCITY` protocol message** carrying target linear & angular velocity, fed into the firmware's existing speed loop (`KP_SPEED`/`KI_SPEED` already exist — they need a setpoint from cmd_vel, not a mode enum). Replace bang-bang `_cmd_vel_callback`. *Nav2 control blocker.* — firmware + protocol + bridge.
3. **Add `robot_localization` EKF** (`two_d_mode: true`), fuse wheel odom + IMU yaw-rate; make EKF the sole publisher of `odom→base_link` and remove that broadcast from the bridge.
4. **Reconnect + re-seed logic** in the serial reader; heartbeat watchdog.
5. **Raise odom covariances** to reflect slip; tune EKF to distrust encoder yaw.
6. **Nav2 bringup** with RPP controller + NavFn planner; document the dead-reckoning localization limitation prominently.

### Do NOT use
- **`ros2_control` / `diff_drive_controller`** — motor loop is on the MCU; host only bridges serial. Web search surfaces diff_drive_controller as the "standard" odom source, but it does not fit this split architecture.
- **AMCL** — single beam fails the sensor model (`max_beams < 2`). Do not put it in the nav launch.
- **The `sim_bridge_node` pitch-in-TF** for any SLAM/Nav2 run — breaks the 2D `base_link` assumption.
- **DWB/MPPI** controllers for v1 — unnecessary tuning/compute for this platform.

## Confidence

| Recommendation | Confidence | Reasoning |
|----------------|------------|-----------|
| Nav2 available on Kilted (`ros-kilted-navigation2`) | HIGH | Confirmed released into Kilted 2025-06-02 (ROS index / discourse) |
| AMCL unusable with single beam | HIGH | Primary source: `nav2_amcl` likelihood-field-prob model requires `max_beams >= 2` |
| slam_toolbox gives ≈identity `map→odom` (no nav correction) | HIGH | Direct consequence of `use_scan_matching:false` in the project's own config |
| Odometry twist required by Nav2 | HIGH | Nav2 odom setup docs: Odometry msg must carry velocity |
| TF chain `map→odom→base_link` + static sensor TFs | HIGH | Nav2 transforms setup guide; REP-105 |
| IMU orientation is pitch not yaw; fuse `gz` instead | HIGH | Direct read of `serial_bridge_node.py` orientation construction |
| robot_localization EKF (2D) is the right fusion tool | HIGH (tool) / MEDIUM (net benefit) | Standard package; benefit limited by no absolute correction on this robot |
| `ros-kilted-robot-localization` binary exists | MEDIUM | Standard naming convention; not seen explicitly listed for Kilted — verify with apt-cache |
| Replace bang-bang motion with velocity setpoint | MEDIUM | Sound engineering inference from firmware (`KP_SPEED`/`KI_SPEED` exist); not yet validated against live firmware behavior |
| BT reconnect/watchdog patterns | MEDIUM | Standard pyserial/ROS patterns; specific HC-05 latency behavior unverified on this hardware |
| Self-balancing degrades odom/IMU | MEDIUM | Physically sound; magnitude of degradation not measured (balance not yet stable per PROJECT.md) |

**Sources:**
- [Nav2 Setting Up Odometry](https://docs.nav2.org/setup_guides/odom/setup_odom.html)
- [Nav2 Setting Up Transformations](https://docs.nav2.org/setup_guides/transformation/setup_transforms.html)
- [Nav2 Smoothing Odometry using robot_localization](https://docs.nav2.org/setup_guides/odom/setup_robot_localization.html)
- [Nav2 AMCL configuration](https://docs.nav2.org/configuration/packages/configuring-amcl.html)
- [nav2_amcl likelihood_field_model_prob.cpp (min beams)](https://github.com/ros-navigation/navigation2/blob/main/nav2_amcl/src/sensors/laser/likelihood_field_model_prob.cpp)
- [ROS2 Kilted Kaiju release](https://docs.ros.org/en/kilted/Releases/Release-Kilted-Kaiju.html)
- [navigation2 Kilted release repo](https://github.com/ros2-gbp/navigation2-release)
- [robot_localization ROS index](https://index.ros.org/p/robot_localization/)
