# ARCHITECTURE — System Design Patterns
_Research date: 2026-06-05_

## Summary

The canonical Nav2 differential-drive architecture (TF tree `map → odom → base_link → sensors`, lifecycle-managed planner/controller/BT servers, layered costmaps) is well-documented and maps cleanly onto most diff-drive robots. **It does not map cleanly onto this robot.** Three hardware realities break the textbook pattern: (1) firmware accepts only discrete motion modes, not continuous velocity, so Nav2's smoothly-varying Twist is destroyed by bang-bang discretization; (2) the single-beam HC-SR04 cannot feed AMCL or scan-matched slam_toolbox localization, so map-relative localization is fundamentally degraded; (3) the self-balancing dynamics inject oscillation into wheel encoders, corrupting raw odometry. This document treats the canonical pattern as the baseline and focuses on the adaptations each constraint forces — most importantly a new continuous-velocity firmware command (prerequisite for meaningful Nav2), a robot_localization EKF (genuinely required here, not optional), and `collision_monitor` consuming `sensor_msgs/Range` directly as the obstacle-safety layer.

---

## Canonical TF2 Tree

The standard Nav2 diff-drive tree, with **who publishes each edge for this robot**:

```
map                          ← published by: slam_toolbox (map → odom correction)
 └─ odom                     ← published by: serial_bridge_node (odom → base_link)  *currently*
     └─ base_link                 should move to: robot_localization ekf_node (see below)
         ├─ imu_link         ← static, robot_state_publisher (from URDF)
         ├─ ultrasonic_link  ← static, robot_state_publisher (from URDF)
         ├─ left_wheel_link  ← static (or continuous if animating), robot_state_publisher
         └─ right_wheel_link ← static, robot_state_publisher
```

**Edge ownership rules (Nav2 requires exactly one publisher per edge):**

| Edge | Canonical publisher | This robot — current | This robot — target |
|------|--------------------|----------------------|---------------------|
| `map → odom` | localization (AMCL / slam_toolbox) | **not published** (no localization running) | slam_toolbox (continuous mapping mode during nav) |
| `odom → base_link` | EKF (robot_localization) or wheel-odom node | serial_bridge_node (raw wheel odom) | **robot_localization `ekf_node`** (fuses wheel odom + IMU yaw) |
| `base_link → imu_link` etc. | robot_state_publisher (static, from URDF) | robot_state_publisher (running) | unchanged |

**Verified against existing launch files:** `robot_state_publisher` **does** run in `tumbller.launch.py` (lines 29–32), so the static `base_link → *sensor*` chain is already published. The only missing edge for SLAM is `map → odom` (supplied by slam_toolbox once mapping runs); for Nav2 against a saved map, `map → odom` must come from a localization source — and that is the deepest problem (see robot_localization and slam_toolbox sections).

**Frame-ID consistency requirement:** `imu_link`, `base_link`, `ultrasonic_link` are declared in `tumbller_description` URDF and hard-coded as frame_id params in `serial_bridge_node.py`. Nav2 costmap `global_frame`/`robot_base_frame` and the EKF `base_link_frame`/`odom_frame`/`world_frame` params must use these exact names.

---

## Nav2 Component Graph

Standard Kilted Nav2 lifecycle nodes (all managed by `lifecycle_manager`):

```
                        /tf, /tf_static, /map
                              │
        ┌─────────────────────┼──────────────────────────────┐
        ▼                     ▼                               ▼
┌───────────────┐   ┌──────────────────┐          ┌────────────────────┐
│ planner_server│   │ controller_server│          │ bt_navigator       │
│  global costmap│   │  local costmap   │          │  behavior tree     │
│  NavFn / Smac │   │  RPP controller  │◄─────────│  orchestrates       │
└───────┬───────┘   └────────┬─────────┘          │  plan→control→recov │
        │ path               │ cmd_vel (TwistStamped)        └─────────┬──────────┘
        └────────────────────┤                                        │
                             ▼                              ┌──────────▼─────────┐
                   ┌──────────────────┐                    │ behavior_server    │
                   │ velocity_smoother│                    │ spin/backup/wait   │
                   └────────┬─────────┘                    └────────────────────┘
                            ▼ smoothed TwistStamped (/cmd_vel_nav)
                   ┌──────────────────┐   ◄── teleop cmd_vel (/cmd_vel_teleop, higher priority)
                   │ twist_mux        │
                   └────────┬─────────┘
                            ▼ muxed cmd_vel
                   ┌──────────────────┐   ◄── sensor_msgs/Range (/tumbller/ultrasonic_range)
                   │ collision_monitor│       FINAL GATE — e-stop / slowdown polygon
                   └────────┬─────────┘       protects BOTH teleop and Nav2
                            ▼ /tumbller/cmd_vel (final, gated)
                   ┌──────────────────┐
                   │ serial_bridge    │  → CMD_VELOCITY frame → firmware
                   └──────────────────┘
```

**Kilted-specific nodes/servers (confirmed current set):**

| Node | Role |
|------|------|
| `bt_navigator` | Runs the behavior tree, sequences planning/control/recovery |
| `planner_server` | Global path planning over global costmap (default NavFn; Smac for kinematically-feasible) |
| `controller_server` | Local trajectory tracking over local costmap (use **Regulated Pure Pursuit**) |
| `smoother_server` | Optional path smoothing (post-planning) |
| `behavior_server` | Recovery behaviors: spin, back_up, wait, drive_on_heading |
| `velocity_smoother` | Smooths controller output to respect accel limits |
| `collision_monitor` | Independent last-line safety; consumes raw sensor sources, bypasses costmaps |
| `waypoint_follower` | Optional multi-goal sequencing |
| `lifecycle_manager` | Configures/activates all of the above |

**CRITICAL Kilted change — TwistStamped.** In Kilted, Nav2's default `cmd_vel` message type is `geometry_msgs/TwistStamped`, not `Twist`. The existing `serial_bridge_node.py` subscribes to `geometry_msgs/Twist` (line 183). This **will not connect** to Nav2 Kilted output without either changing the bridge subscription to `TwistStamped` or setting Nav2's `enable_stamped_cmd_vel: false`. Recommend updating the bridge (and `sim_bridge`) to `TwistStamped` to stay on the Kilted-default path; stamps also let the bridge reject stale commands. **Confidence: HIGH** (Nav2 migration notice + Kilted release notes).

**Controller choice: Regulated Pure Pursuit (RPP), not DWB.** For a diff-drive that cannot strafe, runs at low speed, and has noisy odometry, RPP produces smoother commands and is the current recommended default for diff/ackermann robots; DWB's value (sampling lateral motions) is wasted on a non-holonomic base. **Confidence: HIGH** (Nav2 docs + community consensus).

---

## slam_toolbox Integration Pattern

Two canonical patterns exist; this robot can only use one of them well.

**Pattern A — map then AMCL (textbook, NOT viable here).**
```
slam_toolbox (mapping) → save .pgm/.yaml → map_server (serve) + amcl (localize) → Nav2
```
AMCL is a particle filter that scores each particle against the laser scan. With **one range value per scan**, there is almost no measurement information to weight particles — the filter will not converge. **Reject AMCL for this robot.**

**Pattern B — slam_toolbox continuous / lifelong (RECOMMENDED, but degraded).**
```
slam_toolbox (online_async, continuous) ──publishes map→odom──┐
                                                              ▼
                                            Nav2 (planner/controller on live /map + TF)
```
Run slam_toolbox continuously during navigation so it supplies the `map → odom` transform directly (no separate AMCL needed). **However**: slam_toolbox localization relies on scan-matching to correct drift, and this config has `use_scan_matching: false` (single beam has no geometry to match). So slam_toolbox here effectively re-publishes odometry as `map → odom` with no real correction.

**Conclusion (the sentence the phase-planner must budget against):** With single-beam + scan-matching disabled, **nothing meaningfully publishes a *corrected* `map → odom`** — `map_server` serves the saved `.pgm` purely to populate the global costmap, while the `map → odom` transform is effectively static/dead-reckoned. **Navigation accuracy is therefore bounded entirely by raw odometry drift.** This is the deepest research risk in the project; NAV2-02/NAV2-03 require dedicated tuning and an explicit drift-budget validation.

**For NAV2-01 (launch against a saved map):** the practical path is `map_server` serving the saved `.yaml` for a static global costmap, with slam_toolbox in localization mode (or a one-shot static `map→odom` from the initial pose). Honest framing for the roadmap: *autonomous navigation will work over short distances before odometry drift exceeds tolerance; loop-scale autonomy is out of reach without scan geometry.* This aligns with the already-acknowledged "no loop closure" limitation in PROJECT.md.

---

## robot_localization Assessment

**Verdict: YES — use it, and it is genuinely required here, not the optional add-on it is for clean diff-drive robots.**

Rationale: the self-balancing platform oscillates its wheels continuously to hold vertical. That oscillation injects noise (and small bias) into encoder-derived odometry. With no scan-matching localization to correct map-relative drift, the **only** realistic drift mitigation is fusing wheel odometry with the IMU. A `robot_localization` `ekf_node` fusing wheel-odom (x velocity) + IMU yaw rate gives a cleaner `odom → base_link` than raw encoders alone.

**Configuration for this robot (important caveats):**
- The IMU sits on a **pitching body** (the chassis tilts ±degrees to balance). Do **not** feed roll/pitch or world-frame orientation into the EKF as robot heading — the pitch axis is balance motion, not navigation. Fuse **only yaw rate (`vyaw`/`wz`)** from the gyro and the **planar velocities** from wheel odom. Configure the EKF in 2D mode (`two_d_mode: true`) so it zeroes z/roll/pitch.
- `ekf_node` publishes `odom → base_link`; serial_bridge must then **stop** publishing that transform (Nav2 requires exactly one publisher per edge). serial_bridge keeps publishing `/tumbller/odom` as an EKF *input*, but with `publish_tf: false`-equivalent behavior.
- The `kalman_angle` already computed in firmware is the *balance* angle (tilt from vertical), not a navigation orientation — keep it on `/tumbller/balance_angle` for monitoring; it must **not** enter the EKF.

**Confidence: MEDIUM-HIGH.** robot_localization's role is well-established; the balancing-IMU axis caveat is reasoned from this robot's physics and should be validated empirically during integration.

---

## twist_mux Pattern

`twist_mux` is a standard, separately-packaged node (`ros-teleop/twist_mux`, available for Kilted) that multiplexes multiple velocity sources by priority and supports `std_msgs/Bool` locks (e-stop). **Confirmed available for Kilted.**

**Recommended priority ladder (higher number wins):**

| Source | Topic | Priority | Notes |
|--------|-------|----------|-------|
| E-stop lock | `/e_stop` (Bool) | lock | Zeroes all output when engaged |
| Teleop (keyboard/joy) | `/cmd_vel_teleop` | 100 | Human override always beats autonomy |
| Nav2 | `/cmd_vel_nav` | 10 | Autonomous navigation |

This satisfies TELEOP-01 (drive while mapping) and lets a human seize control mid-navigation.

**TwistStamped caveat:** classic `twist_mux` muxes `geometry_msgs/Twist`. Newer releases support `TwistStamped` via a parameter; verify the Kilted-packaged version's stamped support, or place twist_mux upstream of a Twist→TwistStamped adapter (or keep the whole chain on TwistStamped if the packaged version supports it). **Confidence: MEDIUM** — twist_mux availability HIGH; stamped-message support needs version verification at integration time.

**collision_monitor placement — FINAL GATE (after twist_mux).** Place `collision_monitor` as the **last node before serial_bridge**, downstream of twist_mux, consuming the HC-SR04 as a `sensor_msgs/Range` source. Final-gate placement means the single forward beam protects **both teleop and autonomous** motion — a human driving forward into a wall is stopped just as Nav2 is. (Placing it only on Nav2's output would leave teleop unprotected; that is the inferior option and is not recommended.) The collision monitor natively supports `Range` messages (verified against the Nav2 collision_monitor README: supported source types are LaserScan, PointCloud2, **Range (IR/sonar)**, and Costmap). A `stop`/`slowdown` polygon driven directly by `Range` is far more appropriate for one forward beam than inflating it into a costmap obstacle layer. **Confidence: HIGH.**

---

## Suggested Build Order

Each step is gated by the constraint it unblocks — not a generic order.

1. **Continuous-velocity firmware command (`CMD_VELOCITY`).** *Unblocks everything.* Add a host→firmware message carrying scaled `int16` linear + angular velocity; map it into the balance controller's speed/turn setpoints (the speed and turn PID loops already exist). Replace the bang-bang `cmd_vel` callback. Without this, Nav2's continuous Twist is destroyed by FORWARD/BACKWARD/TURN/STANDBY thresholding and neither precise goal-reaching (NAV2-02) nor smooth obstacle avoidance (NAV2-03) is achievable. **Prerequisite for all Nav2 work.**

2. **Switch bridge to TwistStamped + single TF owner.** Update `serial_bridge_node` (and mirror in `sim_bridge_node`) to subscribe `geometry_msgs/TwistStamped`, matching Kilted Nav2 default. Decide the `odom → base_link` owner now (will become the EKF in step 3).

3. **robot_localization EKF.** Add `ekf_node` fusing wheel odom (planar velocity) + IMU yaw rate, `two_d_mode: true`. EKF publishes `odom → base_link`; remove that transform from serial_bridge. Validate the heading axis against the balancing IMU caveat. *Unblocks usable odometry under balancing oscillation.*

4. **twist_mux + teleop.** Wire the priority ladder so teleop and Nav2 share the bus, with an e-stop lock. Satisfies TELEOP-01 and is needed before turning Nav2 loose. *Unblocks safe human override.*

5. **Nav2 bringup against a saved map.** map_server + slam_toolbox (continuous/localization) supplying `map → odom`; planner_server (NavFn), controller_server (RPP), bt_navigator, behavior_server, velocity_smoother, lifecycle_manager. Standard param tree (`nav2_params.yaml`) with frame IDs matched to URDF. Satisfies NAV2-01.

6. **collision_monitor as final-gate Range safety layer.** Add collision_monitor downstream of twist_mux, consuming `/tumbller/ultrasonic_range` (`sensor_msgs/Range`) with stop+slowdown polygons. This is how the single beam contributes to NAV2-03 — *not* via costmap obstacle layers.

7. **Tuning + validation.** RPP lookahead/velocity limits, costmap inflation, goal-checker tolerances. Validate NAV2-02/NAV2-03 with explicit acknowledgment that drift bounds the usable navigation range.

---

## Gaps in Current Architecture

| Gap | Impact | Resolution |
|-----|--------|-----------|
| **No continuous-velocity firmware path** | Nav2's smooth Twist collapses to 4 discrete modes — precise navigation impossible | Add `CMD_VELOCITY` message (build step 1) — **highest-priority gap** |
| **Bridge subscribes to `Twist`, Kilted Nav2 emits `TwistStamped`** | cmd_vel topics won't connect out of the box | Switch bridge + sim to `TwistStamped` (step 2) |
| **No `map → odom` publisher / no viable localization** | Nav2 cannot run against a saved map; AMCL non-viable (single beam) | slam_toolbox continuous mode supplies `map→odom` (degraded, no correction) — flag as deepest risk |
| **Raw wheel odometry, no IMU fusion** | Balancing oscillation corrupts odometry; nothing corrects drift | robot_localization EKF (step 3) |
| **serial_bridge owns `odom → base_link` directly** | Conflicts with EKF once added (two publishers on one edge) | Hand edge ownership to `ekf_node`; bridge stops broadcasting it |
| **No twist_mux** | Cannot blend teleop + Nav2; no clean e-stop | Add twist_mux priority ladder (step 4) |
| **HC-SR04 only feeds slam_toolbox `/scan`** | No runtime obstacle-stop during autonomous nav | collision_monitor `Range` source, final gate (step 6) |
| **No Nav2 packages/params in workspace** | No bringup, no `nav2_params.yaml`, no lifecycle_manager wiring | New `tumbller_navigation` package (step 5) |

**Already in place (no gap):** `robot_state_publisher` runs in `tumbller.launch.py`, so the static `base_link → sensor` TF chain exists; URDF frame IDs are consistent with bridge params; `sim_bridge` mirrors the real bridge for hardware-free Nav2 testing.

---

## Sources

- [Nav2 documentation (Kilted / 1.0.0)](https://docs.nav2.org/) — component graph, lifecycle servers — HIGH
- [Nav2: Jazzy→Kilted migration](https://docs.nav2.org/migration/Jazzy.html) — TwistStamped default change — HIGH
- [Nav2 TwistStamped migration notice (ROS Discourse)](https://discourse.openrobotics.org/t/notice-nav2-migrated-to-twiststamped-to-replace-twist-for-cmd-vel-topics/40944) — HIGH
- [Nav2 Regulated Pure Pursuit docs](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html) — RPP for diff-drive — HIGH
- [Nav2 collision_monitor README](https://github.com/ros-navigation/navigation2/tree/main/nav2_collision_monitor) — Range source support, polygon actions — HIGH
- [slam_toolbox (SteveMacenski)](https://github.com/SteveMacenski/slam_toolbox) — localization/lifelong modes, scan-matching dependence — HIGH
- [slam_toolbox localization performance (Issue #285)](https://github.com/SteveMacenski/slam_toolbox/issues/285) — drift without scan matching — MEDIUM
- [twist_mux (ros-teleop)](https://github.com/ros-teleop/twist_mux) + [ROS index Kilted](https://index.ros.org/p/twist_mux/) — availability, priority/lock model — HIGH (availability), MEDIUM (TwistStamped support version)
- [robot_localization docs](http://docs.ros.org/en/melodic/api/robot_localization/html/index.html) — EKF fusion model — MEDIUM
- Existing repo: `ros2_ws/src/tumbller_bringup/launch/tumbller.launch.py`, `serial_bridge_node.py` — verified current state — HIGH
