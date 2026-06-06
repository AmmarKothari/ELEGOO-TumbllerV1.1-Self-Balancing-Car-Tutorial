# FEATURES — What to Build
_Research date: 2026-06-05_

## Summary

A working ROS2 Nav robot needs a small, non-negotiable core: correct TF/odometry, a teleop path with a safety override, map save/load, and a Nav2 launch that can actually command the base. For **this** robot the single-beam HC-SR04 and the self-balancing platform reshape the usual feature list — several "table stakes" Nav2 features (AMCL localization, costmap obstacle avoidance, recovery behaviors) are degraded or non-functional and must be planned as such rather than assumed to "just work." The highest-leverage features are the unglamorous foundations (TF correctness, odometry covariance, e-stop-as-zero-twist) that hobbyist builds routinely skip and then pay for during the Nav2 phase.

## Table Stakes (Must Have)

Features every working ROS2 Nav robot needs. For this robot, "needed" is split between **universally needed** and **needed-but-degraded-by-single-beam**.

### Universally needed (build these, they work)

| Feature | Why it's table stakes | Project note |
|---|---|---|
| **Correct TF tree** (`map`→`odom`→`base_link`→sensor frames) | Nav2, slam_toolbox, and RViz all assume a valid, gap-free TF tree with sane timestamps. A broken tree is the #1 silent failure. | `robot_state_publisher` from the URDF publishes static joints; serial_bridge must publish `odom`→`base_link`; slam_toolbox owns `map`→`odom`. Confirm no node double-publishes a transform. |
| **`robot_state_publisher` + URDF** | Publishes static and joint transforms; gives RViz a robot model. Already a project package (`tumbller_description`). | Verify `imu_link` and `ultrasonic_link` frame IDs match what serial_bridge stamps on `/imu/data` and `/scan`. |
| **Odometry with covariance set** (ROS2-02/03) | slam_toolbox with `use_scan_matching:false` rests **entirely** on odometry — there is no scan correction to fall back on. Bad odom = bad map, full stop. | Encoder odom on a balancing platform slips. Covariance must reflect that (do not leave default/zero). This is the foundation everything else stands on. |
| **IMU in SI units with covariance** (ROS2-03) | `sensor_msgs/Imu` consumers expect rad/s and m/s²; raw MPU6050 counts will silently corrupt any fusion. | Raw → SI conversion (16384 LSB/g, 131 LSB/°/s) plus an orientation covariance. Document which fields are valid (the firmware sends a Kalman tilt, not a full quaternion). |
| **Keyboard teleop** (TELEOP-01/02) | The only way to drive the map-building run. Without it, SLAM never gets data. | `teleop_twist_keyboard` → `cmd_vel`. Must respect the balancing platform's low max speed. |
| **`twist_mux` with e-stop priority** | Multiple `cmd_vel` sources (teleop + Nav2) will conflict; you need deterministic arbitration and a manual override. | **Platform-specific: e-stop = publish zero twist at highest priority, NOT a motor kill.** Cutting motor power topples a self-balancing robot. The "stop" is "hold position upright." |
| **Velocity / acceleration smoothing** | Reduces motor wear and command jitter. | More important than usual here: jerky `cmd_vel` steps can destabilize the balance loop and tip the robot. `nav2_velocity_smoother` or a smoothing step in the bridge. |
| **Live map in RViz** (SLAM-01/02) | The core demo. slam_toolbox publishes `/map`; RViz displays it. | Config already tuned for single beam (`scan_buffer_size:1`, no scan matching/loop closing). |
| **Map save/load** (MAP-01) | Nav2 needs a static map to launch against. slam_toolbox "Serialize Map" saves the pose-graph; `map_saver_cli` saves pgm/yaml. | Save **both**: the serialized pose-graph (for slam_toolbox localization mode) and the pgm/yaml (for `map_server` / human inspection). |
| **Nav2 lifecycle bringup** (NAV2-01) | Nav2 nodes are lifecycle nodes; `lifecycle_manager` must configure+activate them in order or the stack hangs silently. | Use the standard Nav2 bringup launch as the base; don't hand-roll lifecycle ordering. |
| **`use_sim_time` discipline** | A single node with the wrong `use_sim_time` produces TF extrapolation errors that look like a TF bug. | One of the most common hobbyist time-sinks. Set it consistently; the `sim_bridge_node.py` work-in-progress makes this a live concern. |

### Needed but **degraded** by the single-beam sensor (plan honestly, don't assume working)

| Feature | Standard expectation | Reality on this robot |
|---|---|---|
| **Localization against saved map** (NAV2-01) | AMCL particle filter against a multi-beam laser scan. | **AMCL will not localize from one forward beam.** Use slam_toolbox **localization mode** (pose-graph + odometry) or run continuous SLAM and feed `map`→`odom` directly. This is the load-bearing unknown for the whole Nav2 milestone — decide the localization source before building NAV2-01. |
| **Costmap obstacle layer / obstacle avoidance** (NAV2-03) | Obstacle + inflation layers populated by a 360°-ish scan; robot routes around obstacles. | One beam at 0° sees **only straight ahead**. The obstacle layer is nearly empty; "avoidance" is really "stop/back-off when something is dead ahead." Frame NAV2-03 as forward-collision-avoidance, not full obstacle navigation. |
| **Recovery behaviors** (spin, backup, clear costmap) | Recover from being stuck or from stale costmap obstacles. | Costmap-clearing recoveries are mostly moot (almost no obstacle data to clear). `backup` and `wait` are usable; `spin` on a balancing robot is risky and odom-corrupting. Keep a minimal recovery subtree. |
| **Global + local planner** (NAV2-02) | Planner over a populated costmap; controller follows the path. | Planning works (static map exists); the weak link is pose accuracy feeding the controller, not the planner itself. Expect goal tolerance to need loosening. |

## Differentiators (Worth Adding)

Features that meaningfully improve the learning/demo value for a teaching platform.

| Feature | Value | Cost note |
|---|---|---|
| **Live PID tuning over the wire** (dynamic reconfigure → firmware) | Turns balance tuning from a flash-recompile loop into a live knob — huge for the BALANCE-01/02 work. | **Requires a new protocol message (e.g. `CMD_SET_PID`); today PID constants are build-time `-D` macros.** Real firmware + protocol cost. See Dependencies. |
| **Diagnostics dashboard** (`diagnostic_updater` / `diagnostic_aggregator`) | Surfaces serial link health, heartbeat liveness, battery, frame rate in one RViz/rqt panel. | Heartbeat (0x04) and battery already exist on the wire; wrapping them in `diagnostic_msgs` is modest effort and high teaching value. |
| **Balance-angle / fall-state telemetry as a topic** (`/balance_angle` already exists) | Plotting tilt vs. cmd_vel live makes the control loop legible while tuning. | Already published; add an rqt_plot/Foxglove-style layout. Low cost. |
| **Odometry-vs-ground-truth logging** | Quantifies wheel slip — the central limitation — and justifies covariance values. | Pairs naturally with rosbag2/MCAP recording already in the project. |
| **Single-beam "sweep" mapping technique** (drive in slow rotations to paint walls) | A learning differentiator: shows how to extract map coverage from a degenerate sensor. | Pure technique/docs, near-zero code. |
| **Goal-pose demo bringup** (one launch: map_server + localization + Nav2 + RViz with goal tool) | The headline demo (NAV2-02) as a single reproducible command. | Composition/launch effort; pays off as the milestone deliverable. |

## Anti-Features (Don't Build)

Features that add complexity without value for this use case.

| Anti-feature | Why skip |
|---|---|
| **AMCL localization** | Cannot work with a single forward beam. Building it wastes the NAV2-01 budget. Use slam_toolbox localization mode instead. |
| **Loop closure / scan matching tuning** | Already disabled by design and physically impossible with one beam (PROJECT.md "Out of Scope"). Do not revisit. |
| **Voxel / 3D costmap layers** | No 3D sensing; flat indoor floor. 2D static + minimal obstacle layer is all the data supports. |
| **`assisted_teleop` / `drive_on_heading` exotic recoveries** | Overkill for a single-beam balancing robot; adds BT-config surface for no demo gain. |
| **Multi-source sensor fusion via `robot_localization` EKF** | Tempting, but with one IMU + slipping wheel encoders and no GPS/scan, an EKF mostly launders bad odom. Get raw odom + covariance honest first; revisit only if it demonstrably helps. |
| **Custom behavior tree authoring** | Nav2's default `navigate_to_pose_w_replanning_and_recovery` is fine. Authoring custom BTs is a deep rabbit hole with no payoff for this scope. |
| **Web / cloud / Foxglove UI, multi-robot** | Explicitly out of scope in PROJECT.md (RViz2, single robot, local laptop). |
| **Motor-kill e-stop** | Actively harmful on a balancing platform — it falls over. Stop = zero twist. |

## Feature Complexity

Rough effort per area (S = hours, M = a day or two, L = multi-day / research-heavy).

| Area | Effort | Notes |
|---|---|---|
| Odometry + covariance correctness | **M** | Math is easy; getting covariance honest for a slipping balancer needs empirical work. Foundation — do not rush. |
| TF tree validation | **S–M** | Mostly verification (`tf2_echo`, `view_frames`); painful only when something double-publishes. |
| IMU SI conversion + covariance | **S** | Known constants; main risk is mislabeling which quaternion fields are valid. |
| Keyboard teleop | **S** | Off-the-shelf `teleop_twist_keyboard`. |
| twist_mux + zero-twist e-stop + smoothing | **M** | Config is small; the platform-specific semantics (zero twist, smoothing for stability) are the thought cost. |
| slam_toolbox live map | **S** | Config exists; tuning coverage technique is iterative. |
| Map save/load (both formats) | **S** | Service calls + `map_saver_cli`. |
| Nav2 lifecycle bringup | **M** | Standard launch; debugging lifecycle/TF/time issues is where time goes. |
| Localization mode (slam_toolbox) | **L** | The genuine unknown; budget research time. |
| Obstacle/collision avoidance (single beam) | **M–L** | Reframing + tuning a degraded costmap; expect experimentation. |
| Live PID tuning over wire | **L** | New protocol message + firmware handler + ROS2 param bridge. Cross-cutting (firmware + protocol + ROS2). |
| Diagnostics dashboard | **S–M** | Wrap existing heartbeat/battery in `diagnostic_msgs`. |

## Dependencies Between Features

```
URDF + robot_state_publisher
        │
        ▼
Valid TF tree (map→odom→base_link→sensors) ──┐
        │                                     │
        ▼                                     ▼
Odometry + covariance (ROS2-02/03)      use_sim_time discipline
        │
        ├──────────────┐
        ▼              ▼
slam_toolbox map   Keyboard teleop (TELEOP-01)
   (SLAM-01/02)         │
        │               ▼
        │         twist_mux + zero-twist e-stop + velocity smoother
        │               │   (needed before ANY autonomous cmd_vel is safe)
        ▼               │
Map save/load (MAP-01) ◄┘
        │
        ▼
Localization source decision  ◄── LOAD-BEARING UNKNOWN
   (slam_toolbox localization mode, NOT AMCL)
        │
        ▼
Nav2 lifecycle bringup (NAV2-01)
        │
        ├──────────────┐
        ▼              ▼
Goal-pose nav (NAV2-02)   Forward-collision avoidance (NAV2-03)
                              (degraded; depends on single-beam costmap)

── Independent / cross-cutting tracks ──
Stable balance (BALANCE-01/02) ── gates everything physical; a robot that
        │                          falls cannot map or navigate.
        ▼
Live PID tuning (differentiator)
   requires NEW protocol msg (CMD_SET_PID) ── firmware + protocol.h change.
   Today PID = build-time -D macros, so this is a real feature, not a config.

Diagnostics dashboard ── depends only on existing heartbeat/battery topics.
```

**Critical-path reading for the roadmap:**
1. **Balance stability gates everything** — no point building Nav2 features against a robot that topples. BALANCE-01/02 first.
2. **Odometry + TF correctness is the true foundation** — with no scan matching, the entire map/nav chain rests on odom quality and a valid TF tree. Treat these as their own phase, not a side-effect of the bridge.
3. **Teleop + zero-twist e-stop must precede any autonomous motion** — never run Nav2 without a working manual override on a robot that can fall.
4. **The localization source is the milestone's central risk** — decide slam_toolbox localization mode (not AMCL) before committing the NAV2-01 phase; flag this phase for deeper research.
5. **Live PID tuning carries a protocol cost** — if pursued, it must be scheduled alongside firmware/protocol work, not treated as a ROS2-only config task.

## Sources

- [Nav2 Navigation Concepts](https://docs.nav2.org/concepts/index.html) — HIGH (official)
- [Nav2 Behavior Server (recovery plugins)](https://docs.nav2.org/configuration/packages/configuring-behavior-server.html) — HIGH (official)
- [Nav2 Velocity Smoother](https://docs.nav2.org/configuration/packages/configuring-velocity-smoother.html) — HIGH (official)
- [Nav2 default BT walkthrough](https://navigation.ros.org/behavior_trees/overview/detailed_behavior_tree_walkthrough.html) — HIGH (official)
- [slam_toolbox README (serialize / localization mode)](https://github.com/SteveMacenski/slam_toolbox/blob/ros2/README.md) — HIGH (maintainer repo)
- [slam_toolbox localization restriction (cannot serialize in localization mode)](https://github.com/SteveMacenski/slam_toolbox/blob/ros2/src/slam_toolbox_localization.cpp) — HIGH (source)
- [twist_mux (ros-teleop)](https://github.com/ros-teleop/twist_mux) — HIGH (official package)
- [twist_mux multi-input control walkthrough](https://robofoundry.medium.com/controlling-a-robot-with-multiple-inputs-using-twist-mux-4535b8ed9559) — MEDIUM (community, consistent with official)
- AMCL-needs-multi-beam, single-beam obstacle/recovery degradation, balancing-robot e-stop semantics, PID protocol gap — MEDIUM (synthesis from official docs + project constraints in PROJECT.md/CLAUDE.md; flagged for phase-level validation)
```
