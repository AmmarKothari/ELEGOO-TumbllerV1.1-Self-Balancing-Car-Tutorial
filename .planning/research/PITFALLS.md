# PITFALLS — Common Mistakes to Avoid
_Research date: 2026-06-05_

## Summary

This project stacks several individually-hard problems that compound: a robot that must actively balance to stay upright, a single 0°-beam ultrasonic standing in for a LiDAR, ~1 cm/count single-channel encoders that slip constantly because of balance corrections, and a Bluetooth serial link in the data path. The dominant risk is **sequencing** — every downstream layer (SLAM, Nav2) inherits the errors of the layer below, and the bottom layer (balance) is currently unstable with `angle_zero` hardcoded to `0.0`. The second dominant risk is **dimensional contamination**: a balancing robot pitches its body to move, and naively letting that pitch leak into the planar transform tree (already flagged in `sim_bridge_node.py`) silently corrupts both SLAM and Nav2. Treat map quality as bounded by odometry quality — with `use_scan_matching: false` and `do_loop_closing: false`, slam_toolbox does no correction at all and is a pure dead-reckoning rasterizer.

---

## Critical Pitfalls (Project-Killers)

### 1. Building SLAM/Nav2 on an unstable balance loop
- **Description:** Balance is the foundation. The robot currently "attempts to balance but is unstable" (PROJECT.md), `angle_zero = 0.0` is a placeholder (CONCERNS.md), and the I2C `getMotion6()` call lives *inside* the 5 ms ISR where a bus stall can overrun the tick budget. You cannot tune Nav2 controllers, validate odometry, or evaluate a map on a robot that drifts at rest or falls over.
- **Warning signs:** Robot creeps forward/backward when commanded to hold; oscillates around vertical; falls within the 5 s `MOTOR_ON_MS` test window; encoder counts accumulate while "stationary."
- **Prevention:** Treat balance stability + `angle_zero` calibration (restore `carCalibrate()` from `main.cpp.full`) as a hard gate before any mapping work. Move the I2C read out of the ISR or bound it with a timeout. Restore the full COBS firmware (`main.cpp.full`) — the current stripped sign-test sketch does not speak the protocol `serial_bridge_node.py` expects, so the ROS2 pipeline is non-functional against real hardware today.
- **Phase to address:** BALANCE phase (earliest). Gate all later phases on it.

### 2. Pitch leaking into the planar transform tree
- **Description:** A two-wheel balancer leans forward/back to accelerate — body pitch is *how it moves*. slam_toolbox and Nav2 assume `base_link`/`base_footprint` is planar. The current `sim_bridge_node.py` encodes pitch into the `odom→base_link` quaternion (combined yaw+pitch) for nice Foxglove visuals — this is already flagged in CONCERNS.md. If the real bridge does the same, the laser ray gets projected at the body's pitch angle, range readings land at the wrong height/distance, and the map smears.
- **Warning signs:** Map walls "breathe" or thicken when the robot accelerates/decelerates; `tf` shows non-zero pitch on `base_link`; map looks fine standing still but degrades while driving.
- **Prevention:** Keep the SLAM/Nav2 transform tree strictly 2D. Publish a planar `odom→base_footprint` (yaw only); if you want a pitched body for visualization, put it on a *separate* `base_link→imu_link` or a viz-only frame, never in the chain SLAM consumes. Set `two_d_mode: true` if using robot_localization. Mount the LaserScan frame on the planar footprint, not the pitching body.
- **Phase to address:** ROS2 integration / SLAM-prep phase, before first mapping run.

### 3. Expecting LiDAR-grade maps from one ultrasonic beam
- **Description:** SLAM-02 ("identify room boundaries and doorways") is optimistic for a single forward-facing HC-SR04 beam. The HC-SR04 has a wide (~15–30°) cone, not a thin ray, so it reports the *nearest* surface anywhere in the cone — doorways and corners get rounded/filled. With one beam you only sense what's directly ahead; walls to the side never get measured unless the robot rotates to face them. With `use_scan_matching: false` and `do_loop_closing: false` (correctly set for single-beam), slam_toolbox performs **no** pose correction — the map is exactly your odometry trajectory rasterized with range stamps.
- **Warning signs:** Stakeholders expecting a clean floor plan; map with thick fuzzy walls; doorways closed off; a room only mapped on the side the robot happened to face.
- **Prevention:** Set expectations explicitly in roadmap/docs: this produces a coarse occupancy sketch, not a survey-grade map. Mapping technique matters more than config — drive slowly, rotate to "paint" walls, keep speeds low to minimize slip. Consider a deliberate sweep/spin pattern. Accept that map quality is capped by odometry quality (see #4).
- **Phase to address:** SLAM phase — bake expectation-setting into acceptance criteria.

### 4. Trusting odometry with optimistic covariance
- **Description:** This odometry is worse than a typical hobby robot for three stacked reasons: (a) 20 CPR × 65 mm wheels ≈ 1 cm per count — coarse quantization; (b) single-channel encoders count edges only and *infer direction from `cmd_prev`* — if a motor reverses mid-window the sign is wrong (CONCERNS.md tech debt); (c) a balancing platform micro-slips continuously as it corrects tilt, so wheel rotation ≠ ground travel. If you publish odometry with low (confident) covariance, every downstream consumer trusts garbage. Since slam_toolbox does no correction here, that garbage *is* the map.
- **Warning signs:** Map rotates/drifts during pure translation; closed loops don't close; heading wanders; the robot "thinks" it traveled farther than it did after a slip event.
- **Prevention:** Set odometry covariance honestly high, especially on yaw and x. Strongly prefer fusing IMU yaw via `robot_localization` EKF with `two_d_mode: true` — the MPU6050 gyro gives far better short-term heading than 20 CPR encoders. Start odom-only, add IMU, then tune. Watch for the classic double-publish bug: do **not** let both the bridge and the EKF publish `odom→base_link` — pick one TF authority. Note the IMU's `gyro_z_bias` is calibrated in firmware but the Kalman filter only uses `gx` (CONCERNS.md) — verify yaw rate is actually usable before fusing.
- **Phase to address:** Odometry/sensor-fusion phase, before SLAM acceptance.

### 5. Tuning Nav2 controllers for stop-on-a-dime diff drive
- **Description:** Nav2 controllers (DWB, MPPI, Regulated Pure Pursuit) default to assuming a diff-drive robot that can instantly accelerate, stop, and reverse. A balancer physically cannot — it must lean to accelerate and lean the other way to brake, and a hard `cmd_vel = 0` means "hold position," not "freeze instantly." Aggressive velocity commands or instant reversals will tip the robot. MPPI in particular has documented wobble/instability on diff-drive in tight maneuvers (Nav2 issues #5531, #5375).
- **Warning signs:** Robot tips when Nav2 starts/stops; oscillation near goals; overshoot then violent correction; controller commanding rapid direction flips.
- **Prevention:** Make `nav2_velocity_smoother` mandatory, not optional — set conservative `max_accel` / `max_decel` (signed; decel negative) far below the platform's tip threshold. Cap controller `max_vel_x` and `max_vel_theta` low. Prefer Regulated Pure Pursuit (smooth, curvature-regulated, predictable for diff drive) over MPPI for a first pass. Tune acceleration limits in the controller *and* the smoother so the two agree.
- **Phase to address:** Nav2 phase. Flag for deeper per-controller research.

---

## Common Mistakes (Quality Issues)

### Stamping ROS messages with laptop time instead of firmware time
- **Symptom:** Jittery EKF output, SLAM smearing, time-correlation errors — worse when BT is congested.
- **Fix:** Use the firmware `timestamp_ms` (already in the SENSOR_DATA payload) with a one-time offset to ROS time, rather than `self.get_clock().now()` at receive time. BT adds variable latency; receive-time stamping injects that jitter into every consumer.

### Costmap inflation tuned for dense LiDAR
- **Symptom:** Either phantom walls (a single stray ultrasonic reflection inflates into a large obstacle blob) or a near-blind costmap (one beam can't populate a 360° local costmap, so obstacles to the sides are invisible).
- **Fix:** Keep `inflation_radius` modest and `cost_scaling_factor` tuned so one beam doesn't balloon the map, but recognize the local costmap is mostly blind off-axis — the robot only "sees" forward. Consider marking+clearing carefully; a single beam clears only a thin ray. Don't expect obstacle avoidance to the sides (NAV2-03 is forward-biased by sensor geometry).

### Driving fast to "map quicker"
- **Symptom:** Worse map than slow driving; heavy odometry drift.
- **Fix:** Speed amplifies wheel slip and pitch (which contaminates the beam projection). Slow, deliberate motion with rotations to paint walls produces a far better single-beam map.

### Misreading `cmd_vel = 0` as a stop command
- **Symptom:** Confusion when the robot keeps balancing/holding after a zero twist.
- **Fix:** Zero velocity = hold upright at current position, not motors-off. The balance loop is always active. Nav2's goal-reached behavior should command hold, and any "stop" must remain within balance authority.

---

## Self-Balancing + Nav2 Specific

- **BT latency does NOT threaten balance — this is a key saving grace.** The 5 ms PID loop runs entirely on the ATmega328P, independent of the link. Bluetooth delay/drops affect telemetry and `cmd_vel` responsiveness, not the inner balance loop. Don't waste effort hardening BT for "balance safety" — it's already decoupled.
- **`cmd_vel` is a balance perturbation, not a direct motor command.** Forward velocity is achieved by tilting the setpoint; the speed loop rides on top of the balance loop. Large step changes in `cmd_vel` = large lean = tip risk.
- **Velocity and acceleration ceilings are safety limits, not just tuning.** Cap `max_vel_x`, `max_vel_theta`, and especially accel/decel in both the controller and `velocity_smoother`. Find the empirical tip threshold and stay well under it.
- **Reversals are the most dangerous command.** Going forward→backward requires leaning through vertical and past it; an instant reversal command can overshoot the fall window (±22°, `BALANCE_ANGLE_MIN/MAX`). Smooth all direction changes.
- **Recovery behaviors can tip the robot.** Nav2 spin/backup recovery actions assume a robot that can safely spin in place or back up blindly. Tune their speeds conservatively or disable backup (the robot can't see behind it anyway).

### PID Tuning on Unstable Hardware (area 6)

The project is *currently* in PID sign-test mode (`main.cpp` stripped to a motor sign sketch) — that state embodies the single most important pitfall below.

- **Tuning gains before verifying motor/encoder sign.** With reversed polarity the controller drives *toward* the fall, not away from it. No gain set can stabilize a sign error — this is exactly why the firmware is in sign-test mode now. Verify motor direction and encoder sign first; only then tune gains.
- **Wrong tuning order (coupled loops).** Stabilize the inner balance loop (`KP_BALANCE=55`, `KD_BALANCE=0.75`) *before* layering the outer speed loop (`KP_SPEED`/`KI_SPEED`) and turn loop. Tuning the speed loop on a marginal balance loop couples the two — you can't tell which loop is misbehaving.
- **Chasing `angle_zero` with gains.** A wrong mechanical zero (hardcoded `0.0` today) presents as steady-state drift / creep at rest. The trap is cranking P or I to fix what is actually an offset. Calibrate `angle_zero` (restore `carCalibrate()`) first, then tune.
- **KD amplifies tilt-estimate noise.** High `KD_BALANCE` on a noisy Kalman angle causes audible buzz/jitter; the reflex is to raise KP, which pushes toward tipping. Confirm the tilt signal is clean first — CONCERNS.md notes the Kalman filter only consumes `gx`, so validate the angle source before trusting derivative action.
- **Battery sag shifts motor authority.** Gains tuned at full charge under-drive as `battery_voltage` (in the SENSOR_DATA payload) drops, so a robot that balanced fresh becomes sluggish/unstable later in a run. Tune at a representative mid-charge voltage and watch the battery telemetry.
- **Promoting sign-test firmware to production without removing the 5 s timebox.** The `MOTOR_ON_MS` kill window (CONCERNS.md calls it "catastrophically wrong for a mapping platform") must be removed/reset before any mapping run — easy to forget when restoring `main.cpp.full`.

---

## Single-Beam SLAM Limitations

**What to expect:**
- A coarse occupancy sketch of surfaces the robot drove toward and faced.
- Recognizable large features (a wall directly ahead) if odometry holds for the duration.
- Best results from slow driving with deliberate rotations to sweep the beam across walls.

**What NOT to expect:**
- Clean doorways/corners — the wide HC-SR04 cone rounds and fills them.
- Side walls without rotating to face them — one forward beam is blind to the sides.
- Drift correction — `use_scan_matching: false` means no pose refinement; `do_loop_closing: false` means accumulated error is never corrected. The map *is* the odometry trajectory.
- Survey-grade geometry — this is a learning/demonstration map, correctly out-of-scope for loop closure per PROJECT.md.

**Config notes (already correctly set in `mapper_params_online_async.yaml`):** `use_scan_matching: false`, `do_loop_closing: false`, `scan_buffer_size: 1`, `threads: 1`, `max_laser_range: 4.0`. Do not re-enable scan matching hoping for correction — with one range value there is nothing to match against, and it can destabilize the pose.

---

## BT Serial Gotchas

- **Latency affects telemetry/cmd, not balance** (see above). Right-size the concern.
- **Frame drops with COBS:** A dropped or corrupted byte means the 0x00-delimited frame is malformed; the XOR checksum should reject it. Ensure the parser *resynchronizes* on the next delimiter rather than stalling — verify `_process_byte()` discards a bad frame and continues.
- **20 Hz over 115200 is tight, especially over BT.** 40-byte SENSOR_DATA + COBS + HEARTBEAT must fit the link budget; BT overhead and retransmits eat into it. Watch for backlog/growing latency rather than clean drops.
- **HC-05 must actually be at 115200.** Default is 9600 (PROJECT.md says BT not yet configured). At 9600 the 20 Hz stream cannot fit — symptom is truncated/garbled frames or falling effective rate. Configure via AT mode first.
- **Reconnect handling:** BT links drop. The bridge should survive a disconnect/reconnect without crashing and must re-seed `_enc_left_prev/_enc_right_prev` on reconnect to avoid a phantom odometry jump (the first-frame seeding logic must run again after reconnect, not just at startup).
- **Timestamp from firmware, not host** — repeated here because it's the single highest-leverage BT mitigation for SLAM/EKF quality.

---

## Odometry Quality Gotchas

- **Set covariance honestly high.** 20 CPR ≈ 1 cm/count quantization + continuous balance micro-slip + single-channel direction inference (sign from `cmd_prev`) = noisy odometry. Optimistic covariance makes SLAM and Nav2 trust it blindly.
- **Wheel slip is structural, not incidental.** A balancing platform corrects tilt by spinning wheels; some of that rotation is slip, not travel. There is no "no-slip" regime here. This is the primary reason map quality is odometry-bound.
- **Direction inference is a real bug vector.** If a motor command reverses within an integration window, edge-counting encoders assign the wrong sign and odometry jumps. Smooth `cmd_vel` (see velocity_smoother) reduces mid-window reversals.
- **Fuse IMU yaw.** The MPU6050 gyro beats 20 CPR encoders for heading over short horizons. Use `robot_localization` EKF (`two_d_mode: true`) — but first confirm yaw rate (`gz`) is actually wired through (CONCERNS.md notes `gz` bias is calibrated but the Kalman filter only uses `gx`).
- **One TF authority for `odom→base_link`.** Double-publishing (bridge + EKF) produces TF fights and jitter. Pick one.
- **Keep the SLAM odom frame planar (yaw only).** Reiterating critical pitfall #2 from the odometry side: never publish body pitch into the frame SLAM consumes.

---

## Phase Mapping Summary

| Pitfall | Phase to address first |
|---|---|
| Unstable balance / angle_zero / I2C-in-ISR (#1) | BALANCE (gate everything) |
| Restore full COBS firmware (#1) | BALANCE → ROS2 integration |
| Pitch leaking into TF (#2) | ROS2 integration / SLAM-prep |
| Single-beam map expectations (#3) | SLAM (acceptance criteria) |
| Odometry covariance + IMU fusion (#4) | Odometry / sensor-fusion |
| Nav2 controller accel limits + smoother (#5) | NAV2 (flag for deeper research) |
| BT timestamps / reconnect / resync | ROS2 integration |
| Costmap inflation for sparse beam | NAV2 |

---

## Sources

- [Nav2 Velocity Smoother configuration](https://docs.nav2.org/configuration/packages/configuring-velocity-smoother.html) — HIGH (official docs): `max_accel`/`max_decel` signed per-axis, `deadband_velocity`, `velocity_timeout`.
- [Nav2 Regulated Pure Pursuit](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html) — HIGH (official): curvature-regulated, suited to diff drive, respects velocity/accel constraints.
- [Nav2 MPPI diff-drive wobble (issue #5531)](https://github.com/ros-navigation/navigation2/issues/5531) and [MPPI tuning tips (#5375)](https://github.com/ros-navigation/navigation2/issues/5375) — MEDIUM (maintainer issues): MPPI instability on diff drive in tight maneuvers.
- [robot_localization ekf.yaml](https://github.com/cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml) and [Nav2 robot_localization setup](https://docs.nav2.org/setup_guides/odom/setup_robot_localization.html) — HIGH (official): `two_d_mode`, covariance weighting, start-odom-then-add-IMU, timestamp sync.
- [slam_toolbox README](https://github.com/SteveMacenski/slam_toolbox) and [docs](https://docs.ros.org/en/jazzy/p/slam_toolbox/) — HIGH (official): `use_scan_matching` refines odom pose (off = no refinement), `do_loop_closing` enables global consistency (off = uncorrected drift).
- Project context: `.planning/PROJECT.md`, `.planning/codebase/CONCERNS.md` — HIGH (primary source for hardware-coupling pitfalls).
- Hardware-coupling analysis (balancer pitch, single-channel encoder slip, single-beam cone geometry, BT decoupling from balance loop) — reasoned from project facts; MEDIUM where not externally verifiable.
