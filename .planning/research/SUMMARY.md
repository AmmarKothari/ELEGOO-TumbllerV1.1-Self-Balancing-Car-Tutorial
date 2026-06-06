# Research Summary — Tumbller Indoor Mapping Robot
_Synthesized: 2026-06-05_

## TL;DR

- **The firmware is currently non-functional for the ROS2 pipeline.** `main.cpp` is a stripped motor-sign-test sketch that does not speak the COBS protocol `serial_bridge_node.py` expects, balance is unstable, and `angle_zero` is hardcoded to `0.0`. The full COBS firmware (`main.cpp.full`) must be restored and balance stabilized before *any* mapping/nav work. **This is phase 0.** The `MOTOR_ON_MS` 5 s kill timebox must also be removed before any mapping run.
- **Navigation is dead-reckoning by construction.** A single 0° ultrasonic beam cannot drive AMCL (`max_beams < 2` fails the sensor model) and the slam_toolbox config correctly disables scan-matching/loop-closing. Nothing publishes a *corrected* `map → odom`. Autonomous nav works only over short distances before odometry drift exceeds tolerance — promise a demo, not map-relative accuracy.
- **Everything stacks on odometry quality.** With no scan correction, the map *is* the rasterized odometry trajectory. 20 CPR (~1 cm/count), single-channel direction inference, and continuous balance micro-slip make this odometry poor. Honest (high) covariance + IMU yaw-rate fusion are the only mitigations, and they reduce — never eliminate — drift.
- **Two firmware/protocol changes gate Nav2:** populate odometry **twist** (Nav2 reads velocity) and replace the bang-bang motion enum with a continuous-velocity command (`CMD_VELOCITY`). Plus a Kilted-specific bridge change: Nav2 emits `geometry_msgs/TwistStamped`, the bridge subscribes to `Twist` — they won't connect.
- **The whole stack is conventional Nav2 (slam_toolbox + Nav2 + optional robot_localization EKF) — do NOT add `ros2_control`/AMCL/DWB/MPPI.** Motor control lives on the ATmega; the custom serial bridge is the correct host-side architecture.

## Recommended Stack

| Component | Package (apt, Kilted) | Role | Confidence |
|---|---|---|---|
| Nav2 | `ros-kilted-navigation2`, `ros-kilted-nav2-bringup` | Planning/control/BT/recovery | HIGH |
| slam_toolbox | `ros-kilted-slam-toolbox` | Mapping + (degraded) localization mode | HIGH |
| robot_localization | `ros-kilted-robot-localization` | EKF yaw-rate fusion (verify binary exists) | MEDIUM |
| twist_mux | `ros-kilted-twist-mux` | Teleop/Nav2 arbitration + e-stop lock | HIGH (avail) / MEDIUM (TwistStamped support) |
| teleop_twist_keyboard | `ros-kilted-teleop-twist-keyboard` | Manual driving for map-building | HIGH |
| robot_state_publisher | `ros-kilted-robot-state-publisher` | Static TF from URDF (already running) | HIGH |
| pyserial (existing bridge) | — | COBS serial bridge | HIGH |

**Plugin choices:** Regulated Pure Pursuit controller (smooth, diff-drive-friendly, drift-tolerant) + NavFn planner + default `navigate_to_pose` BT. **Avoid** DWB/MPPI (tuning/compute overkill; MPPI has documented diff-drive wobble).

**OS discrepancy to resolve:** PROJECT.md/CLAUDE.md say Ubuntu 25.04 / Python 3.13, but Kilted apt binaries target **Ubuntu 24.04 / Python 3.12** (the Docker image was already downgraded to 24.04). 24.04 is correct for apt binaries — do not expect Kilted binaries on 25.04. Roadmapper should reconcile this.

## Table Stakes Features

Build these — they work, and the whole stack rests on them:

- **Restored full COBS firmware + stable balance** (BALANCE-01/02) — the physical foundation; nothing downstream is meaningful without it.
- **Correct, single-publisher TF tree** `map → odom → base_link → sensors` — the #1 silent failure; exactly one publisher per edge.
- **Odometry with honest (high) covariance** (ROS2-02) — slam_toolbox does no correction, so bad odom = bad map, full stop.
- **IMU in SI units with covariance** (ROS2-03) — and document that the published orientation is *balance pitch, not yaw*.
- **Keyboard teleop** (TELEOP-01) — the only way to drive a map-building run.
- **twist_mux with zero-twist e-stop** — platform-specific: e-stop = publish zero twist (hold upright), **NOT** motor-kill (which topples the robot).
- **Velocity/acceleration smoothing** — safety, not polish: jerky `cmd_vel` steps lean the body past the ±22° fall window.
- **Live map in RViz** (SLAM-01) + **map save/load** in both formats (MAP-01).
- **Nav2 lifecycle bringup** (NAV2-01) — use standard bringup; don't hand-roll lifecycle ordering.

**Degraded by single beam — plan honestly, do not assume working:** localization against saved map (no AMCL — use slam_toolbox localization mode), costmap obstacle avoidance (NAV2-03 is *forward-collision-avoidance* only), and recovery behaviors (spin is risky on a balancer; backup is blind).

**Differentiators worth adding:** live PID tuning over the wire (needs a new `CMD_SET_PID` message — real firmware cost), diagnostics dashboard (heartbeat/battery already on the wire), balance-angle telemetry plotting, odometry-vs-ground-truth logging.

**Anti-features — do not build:** AMCL, scan-matching/loop-closure tuning, 3D/voxel costmaps, custom BT authoring, motor-kill e-stop, web/cloud/multi-robot.

## Recommended Architecture

- **Keep the custom serial bridge** (pyserial + COBS). Motor control is on the MCU, so host-side `ros2_control`/`diff_drive_controller` is the wrong tool.
- **TF ownership:** `robot_state_publisher` owns static `base_link → sensors` (already running). Decide `odom → base_link` owner explicitly — start with the bridge, hand it to the EKF if/when added. **Never two publishers on one edge.**
- **Keep `base_link` strictly planar (yaw only).** Body pitch is *how a balancer moves* — letting it leak into the SLAM/Nav2 transform tree smears the map. The uncommitted `sim_bridge_node.py` encodes pitch into `odom → base_link` for visuals; that must never feed SLAM/nav.
- **`cmd_vel` chain:** Nav2 → velocity_smoother → twist_mux (teleop priority 100 > nav 10, e-stop lock) → **collision_monitor as the final gate** (consuming HC-SR04 as `sensor_msgs/Range` with stop/slowdown polygons) → serial_bridge. Final-gate placement protects *both* teleop and autonomous motion. This is how the single beam contributes to NAV2-03 — not via costmap obstacle layers.
- **robot_localization EKF:** `two_d_mode: true`, fuse wheel-odom planar velocity + IMU **yaw rate only** (never the balance pitch quaternion). The EKF then owns `odom → base_link` and the bridge stops broadcasting it. (See the ordering nuance under Risks.)
- **slam_toolbox in continuous mode** supplies `map → odom` directly during nav (degraded — no correction), with `map_server` serving the saved `.pgm` to populate the global costmap.

## Critical Build Order

The four research files converge on one spine: **balance gates everything → honest odom/TF/IMU foundation → SLAM (coarse, expectations set) → Nav2 prerequisites → Nav2 + collision safety, with accuracy bounded by drift.**

0. **Restore + stabilize the platform (GATE).** Restore full COBS firmware (`main.cpp.full`), remove the `MOTOR_ON_MS` timebox, verify motor/encoder sign, calibrate `angle_zero` (`carCalibrate()`), then tune the inner balance loop before the outer speed/turn loops. *Rationale:* a robot that falls or drifts at rest cannot map, navigate, or have its odometry validated. No gain set fixes a sign error — verify polarity first. **Flag for deeper research.**

1. **Bring up the ROS2 pipeline correctly.** Validate all 8 topics end-to-end (ROS2-01). Stamp messages with firmware `timestamp_ms` (not laptop receive time). Add BT reconnect + re-seed of `_enc_*_prev`; heartbeat watchdog. Configure HC-05 to 115200 (BT-01/02/03).

2. **Honest odometry + TF foundation.** Populate odometry **twist** (Nav2 blocker), raise covariances to reflect slip, validate the single-publisher planar TF tree (ROS2-02/03). *Treat this as its own phase, not a bridge side-effect* — with no scan correction, the entire map/nav chain rests here.

3. **SLAM mapping** (SLAM-01/02). Drive slow with deliberate rotations to "paint" walls. Bake expectation-setting into acceptance criteria: coarse occupancy sketch, not survey-grade. Map save/load both formats (MAP-01).

4. **Nav2 prerequisites (firmware + bridge).** Add `CMD_VELOCITY` continuous-velocity message into the existing speed/turn PID setpoints (replaces bang-bang); switch bridge + sim to `TwistStamped`; add twist_mux + teleop + zero-twist e-stop (TELEOP-01/02). *Rationale:* Nav2's continuous Twist is destroyed by 4-mode thresholding, and Kilted's TwistStamped default won't connect to a Twist subscriber.

5. **(Optional, after step 2 is honest) robot_localization EKF.** Fuse wheel odom + IMU yaw rate; EKF becomes sole `odom → base_link` publisher. Net benefit here is smoothing + slower yaw drift, not drift elimination.

6. **Nav2 bringup + collision safety** (NAV2-01/02/03). New `tumbller_navigation` package: RPP + NavFn + lifecycle_manager, frame IDs matched to URDF; mandatory velocity_smoother with conservative accel/decel; collision_monitor final gate on `Range`. Document the dead-reckoning limitation prominently. **Flag for deeper research** (controller accel limits, costmap inflation for a sparse beam, localization source).

## Biggest Risks

1. **Building SLAM/Nav2 on an unstable balance loop (project-killer).** Balance is currently unstable, firmware is a sign-test stub, `angle_zero = 0.0`. Mitigation: phase 0 is a hard gate. Also move/bound the I2C `getMotion6()` read currently inside the 5 ms ISR.

2. **No corrected `map → odom` — accuracy is unbounded dead-reckoning.** The load-bearing unknown for the whole Nav2 milestone. AMCL is non-viable; slam_toolbox localization mode gives ≈identity correction. Mitigation: decide the localization source before committing NAV2-01; keep goals short-range; set a drift budget in acceptance criteria; do not promise map-relative accuracy.

3. **Pitch contaminating the planar transform tree.** A balancer leans to move; leaking that pitch into the SLAM chain smears the map (already flagged in `sim_bridge_node.py`). Mitigation: keep `base_link` yaw-only; `two_d_mode: true`; viz-only pitch on a separate frame.

4. **Trusting odometry with optimistic covariance.** Coarse quantization + direction inference from `cmd_prev` + structural balance slip. Mitigation: high covariance, fuse IMU yaw — but first verify `gz` yaw-rate is actually wired through (CONCERNS: Kalman only consumes `gx`). One TF authority only.

5. **Nav2 controllers assuming stop-on-a-dime diff drive.** A balancer must lean to accelerate/brake; instant reversals overshoot the ±22° fall window. Mitigation: RPP over MPPI; mandatory velocity_smoother with conservative signed accel/decel below the empirical tip threshold; smooth all direction changes; conservative/disabled backup recovery.

## Key Research Gaps

Open questions that need phase-specific `--research-phase` work:

- **Localization source for Nav2** (phase 6) — slam_toolbox localization mode vs. static `map → odom` from initial pose. The deepest project risk.
- **`ros-kilted-robot-localization` binary availability** — STACK marks MEDIUM; verify with `apt-cache show` before relying on it (else build from source).
- **twist_mux TwistStamped support** in the Kilted-packaged version — may need a Twist↔TwistStamped adapter.
- **`gz` yaw-rate wiring** — confirm the gyro yaw rate is usable/published before EKF fusion (CONCERNS: Kalman filter only uses `gx`).
- **OS/distro reconciliation** — PROJECT.md (25.04/3.13) vs. Kilted apt target (24.04/3.12). Pick 24.04 for binaries.
- **Empirical tip threshold + balance characterization** — needed before Nav2 velocity/accel ceilings can be set; balance behavior is "not yet described in detail."
- **CMD_VELOCITY mapping into the speed loop** — sound inference (`KP_SPEED`/`KI_SPEED` exist) but unvalidated against live firmware.

## Confidence Assessment

| Area | Confidence | Notes |
|---|---|---|
| Stack | HIGH | Nav2/slam_toolbox/twist_mux availability confirmed; robot_localization binary + twist_mux stamped support are MEDIUM. |
| Features | HIGH (core) / MEDIUM (degraded set) | Table stakes from official Nav2 docs; single-beam degradation reasoned from project constraints, flagged for validation. |
| Architecture | HIGH | Verified against existing launch/bridge files; TwistStamped + collision_monitor Range support from official sources; EKF balancing-IMU caveat reasoned (validate empirically). |
| Pitfalls | HIGH | Grounded in PROJECT.md/CONCERNS.md primary sources + official Nav2/slam_toolbox docs; hardware-coupling magnitudes MEDIUM (not yet measured). |

**Overall: HIGH** on what to build and in what order; **MEDIUM** on quantitative outcomes (drift magnitude, map quality, tip threshold) — all bounded by hardware not yet characterized.

## Sources

Aggregated from STACK.md, FEATURES.md, ARCHITECTURE.md, PITFALLS.md:

- [Nav2 documentation](https://docs.nav2.org/) — component graph, odom/TF setup, RPP, collision_monitor, velocity_smoother — HIGH
- [Nav2 Jazzy→Kilted migration (TwistStamped)](https://docs.nav2.org/migration/Jazzy.html) + [Discourse notice](https://discourse.openrobotics.org/t/notice-nav2-migrated-to-twiststamped-to-replace-twist-for-cmd-vel-topics/40944) — HIGH
- [nav2_amcl likelihood_field_model_prob.cpp (min beams >= 2)](https://github.com/ros-navigation/navigation2/blob/main/nav2_amcl/src/sensors/laser/likelihood_field_model_prob.cpp) — HIGH
- [slam_toolbox (SteveMacenski)](https://github.com/SteveMacenski/slam_toolbox) — localization/lifelong modes, scan-matching dependence — HIGH
- [twist_mux (ros-teleop)](https://github.com/ros-teleop/twist_mux) + [ROS index Kilted](https://index.ros.org/p/twist_mux/) — HIGH (avail) / MEDIUM (stamped)
- [robot_localization docs + ekf.yaml](https://github.com/cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml) — HIGH
- [ROS2 Kilted Kaiju release](https://docs.ros.org/en/kilted/Releases/Release-Kilted-Kaiju.html) + [navigation2 Kilted release repo](https://github.com/ros2-gbp/navigation2-release) — HIGH
- [Nav2 MPPI diff-drive wobble (#5531, #5375)](https://github.com/ros-navigation/navigation2/issues/5531) — MEDIUM
- Project primary sources: `.planning/PROJECT.md`, `.planning/codebase/CONCERNS.md`, `serial_bridge_node.py`, `tumbller.launch.py` — HIGH
