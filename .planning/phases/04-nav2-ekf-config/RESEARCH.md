# Phase 4: Nav2 & EKF Config — Research

**Researched:** 2026-06-08
**Domain:** robot_localization EKF, Nav2 lifecycle stack, map save/load, teleop wiring
**Confidence:** HIGH (codebase findings), MEDIUM (EKF config details verified from official template)

---

## Summary

Phase 4 has no new hardware requirements and no new ROS packages to install — robot_localization, nav2_map_server, and teleop_twist_keyboard were already provisioned in Phase 1 (INFRA-02). All work is configuration files and launch files.

The central challenge is TF tree ownership. The `serial_bridge` and `sim_bridge` both publish `odom → base_link` TF directly. The Phase 4 EKF (robot_localization) must become the sole publisher of that edge. Both bridge nodes must be extended with a `publish_tf` parameter (defaulting to `false` when EKF is active) to suppress their direct TF broadcast while continuing to publish the `/tumbller/odom` topic — which the EKF consumes as a sensor input.

The second challenge is that AMCL is excluded (single-beam sensor, documented in REQUIREMENTS.md out-of-scope table). Without AMCL, nothing publishes `map → odom`. For the Phase 4 no-hardware launch test (NAV2-01 success criterion: "all lifecycle nodes reach active state"), a `static_transform_publisher` identity `map → odom` is the correct validation harness. The slam_toolbox localization mode (Phase 6/7 production path) requires a serialized `.posegraph` file, not just a `.pgm`.

The existing `drive` Makefile target and all teleop wiring must publish to `/tumbller/cmd_vel_raw` (the smoother input), not `/tumbller/cmd_vel`. After Phase 3, the smoother sits between raw input and the bridge. The existing Makefile target remaps to the wrong topic. Additionally, `teleop_twist_keyboard` in Kilted must be invoked with `-p stamped:=true` to emit `TwistStamped` — otherwise the smoother (configured with `enable_stamped_cmd_vel: True`) silently receives nothing.

**Primary recommendation:** Create three new files: `tumbller_localization/config/ekf.yaml`, `tumbller_bringup/launch/nav2.launch.py`, and `tumbller_bringup/launch/teleop.launch.py`. Extend both bridge nodes with a `publish_tf` param. Update the Makefile `drive` target.

---

## Architectural Responsibility Map

| Capability | Primary Tier | Secondary Tier | Rationale |
|------------|-------------|----------------|-----------|
| Sensor fusion (odom + IMU → fused pose) | Host/ROS2 (robot_localization EKF) | — | All computation on host; firmware only streams raw data |
| `odom → base_link` TF broadcast | EKF node (after Phase 4) | Bridge nodes (before Phase 4 / with `publish_tf: false`) | EKF must be sole publisher of this edge |
| `base_link → {imu,ultrasonic,wheels}` TF | robot_state_publisher | — | Fixed joints from URDF; RSP handles these |
| `map → odom` TF (Phase 4 validation) | static_transform_publisher (identity) | slam_toolbox localization mode (Phase 6+) | AMCL excluded; slam_toolbox localization needs `.posegraph` |
| Nav2 lifecycle management | lifecycle_manager | — | Manages map_server, planner, controller, bt_navigator |
| Map persistence (save) | map_saver_cli (nav2_map_server) | slam_toolbox serialize_map | Two distinct mechanisms — `.pgm/.yaml` vs `.posegraph/.data` |
| Map persistence (load) | map_server (nav2_map_server) | — | Serves saved `.pgm` as `/map` OccupancyGrid |
| Velocity command arbitration | nav2_velocity_smoother (Phase 3) | — | Already in place; teleop feeds into smoother input |
| Teleop input | teleop_twist_keyboard → `/tumbller/cmd_vel_raw` | — | Must use `stamped:=true` for Kilted TwistStamped |

---

## Finding 1: No EKF Config Exists — Net-New Work Required

No `robot_localization` YAML config file exists anywhere in the repository. No launch file currently starts `ekf_node` or `ekf_filter_node`. The phrase "EKF" appears only in comments and requirements.

**What needs to be created:**
- A new package `tumbller_localization` (or config dir added to `tumbller_bringup`) containing `ekf.yaml`
- A launch snippet or modified `tumbller.launch.py`/`slam.launch.py` that starts the EKF node
- A `publish_tf` parameter added to both `serial_bridge_node.py` and `sim_bridge_node.py`

[VERIFIED: codebase grep]

---

## Finding 2: Two Publishers of `odom → base_link` — The Critical TF Conflict

Both bridge nodes currently call `self._tf_broadcaster.sendTransform(tf_msg)` unconditionally with `frame_id = "odom"` and `child_frame_id = "base_link"`:

- `serial_bridge_node.py` lines 396–404: broadcasts on every SENSOR_DATA frame (20 Hz)
- `sim_bridge_node.py` `_publish_tf()` (called from `_tick()`): broadcasts on every timer tick (20 Hz)

When the EKF node starts with `publish_tf: true` (its default), TF will have two publishers fighting over `odom → base_link`. The correct fix: add `publish_tf` parameter to both bridge nodes (default `false` in EKF-active launch files, default `true` in bridge-only launch files for backwards compatibility).

[VERIFIED: codebase]

---

## Finding 3: IMU Message Shape — What the EKF Can Safely Fuse

From `serial_bridge_node.py` lines 319–344 (confirmed):

| IMU field | Available | Covariance | Safety for EKF |
|-----------|-----------|------------|----------------|
| `orientation` (x-axis only, Kalman tilt) | Present | `[0.01, -, -; -, 9999, -; -, -, 9999]` | **Do NOT fuse** — encodes balance tilt, not yaw; axis ambiguity unresolved until Phase 5 |
| `angular_velocity.z` (gz / 131 * π/180) | Present | `0.001` rad²/s² | **Safe to fuse** — this is true yaw rate |
| `angular_velocity.x/y` | Present | `0.001` | Do not fuse — cross-axis, balance tilt contamination |
| `linear_acceleration` | Present | `0.04` m²/s⁴ | Do not fuse — balance robot tilt corrupts az reading in `two_d_mode` |

**EKF IMU config conclusion:** Fuse only `angular_velocity.z` (position 11 in the 15-bool array, zero-indexed). Set `imu0_remove_gravitational_acceleration: false` since we are not fusing linear acceleration.

[VERIFIED: codebase] [ASSUMED: IMU Z-axis maps to robot yaw — pending Phase 5 hardware confirmation of physical MPU6050 orientation]

---

## Finding 4: Odometry Message Shape — What to Fuse

From `serial_bridge_node.py` Phase 3 implementation (confirmed from 03-SUMMARY):

| Odom field | Available | Covariance |
|------------|-----------|------------|
| `pose.x`, `pose.y`, `pose.yaw` | Present | `0.1, 0.1, -, -, -, 0.2` |
| `twist.linear.x` | Present (Phase 3 populated) | `0.1` m²/s² |
| `twist.angular.z` | Present (Phase 3 populated) | `0.1` rad²/s² |

**Fuse velocities (vx + vyaw), not absolute pose.** Rationale: Phase 3 explicitly populated `odom.twist` with slip-honest covariances. Fusing absolute pose with `differential: false` would double-integrate and cause the EKF to track the odometry frame directly, losing the benefit of sensor fusion. Fusing velocities lets the EKF integrate cleanly and avoids the absolute-pose constraint that only makes sense when you have a pose reference (e.g., GPS or map matching).

EKF `odom0_config` for velocity fusion: `[false, false, false, false, false, false, true, false, false, false, false, true, false, false, false]`
- Position 6 = `vx` (true), Position 11 = `vyaw` (true), all others false

[VERIFIED: codebase + official template at github.com/cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml]

---

## Finding 5: Nav2 Lifecycle Stack — AMCL Excluded, slam_toolbox as Localizer

From REQUIREMENTS.md out-of-scope table (confirmed):
> "AMCL localization — Non-viable — sensor model requires `max_beams >= 2`; single-beam HC-SR04 fails the filter"

The Nav2 localization options for this robot:
1. **slam_toolbox in localization mode** — requires a serialized `.posegraph` from a prior mapping run; cannot be tested purely from a `.pgm`; this is the Phase 6/7 production path.
2. **map_server only + static `map → odom`** — loads the `.pgm` and publishes `/map`; add a `static_transform_publisher` for identity `map → odom`; sufficient for the Phase 4 launch-cleanness test (NAV2-01 criterion: "all lifecycle nodes reach active state").

**Decision for Phase 4:** Use map_server + static_transform_publisher identity for the NAV2-01 validation harness. Document slam_toolbox localization mode as the Phase 6 path.

Nav2 lifecycle nodes needed for this robot (diff-drive, no costmap validation needed at Phase 4):
- `map_server` (serves static map)
- `planner_server` (RPP global path)
- `controller_server` (RPP local path)
- `behavior_server` (recovery behaviors)
- `bt_navigator` (mission executor)
- `lifecycle_manager_navigation` (manages the above)

**Not included:** `amcl` (excluded), `costmap_2d` (no standalone node — embedded in planner/controller servers), `waypoint_follower` (not needed for Phase 4).

[VERIFIED: codebase constraints] [CITED: docs.nav2.org, Nav2 architecture docs]

---

## Finding 6: Map Save/Load — Two Distinct Mechanisms

From `mapper_params_online_async.yaml` (confirmed):
```yaml
use_map_saver: true
map_file_name: /tmp/tumbller_map
```

This is the **slam_toolbox** serialize path — produces `tumbller_map.posegraph` + `tumbller_map.data` files. This is NOT what SLAM-03 requires.

SLAM-03 requires the **nav2_map_server** path:
- Save: `ros2 run nav2_map_server map_saver_cli -f /path/to/map` produces `map.pgm` + `map.yaml`
- Load: `map_server` with `yaml_filename` param loads `map.yaml` and publishes `/map`

These are distinct workflows. The Makefile has no map-save target. Phase 4 must add one.

[VERIFIED: codebase]

---

## Finding 7: Teleop — Existing Target Points to Wrong Topic

From `Makefile` line 74:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args --remap cmd_vel:=/tumbller/cmd_vel
```

After Phase 3, the cmd_vel chain is:
```
teleop → /tumbller/cmd_vel_raw → [velocity_smoother] → /tumbller/cmd_vel → serial_bridge
```

The existing `drive` target remaps teleop directly to `/tumbller/cmd_vel`, bypassing the smoother. This is incorrect — it would deliver unsmoothed commands that can tip the robot.

**Additionally:** The velocity smoother is configured with `enable_stamped_cmd_vel: True`, which means it subscribes to `TwistStamped` on its input topic. The standard `teleop_twist_keyboard` emits `Twist` by default. In Kilted, the `--ros-args -p stamped:=true` flag makes it emit `TwistStamped`. Without this flag, data silently does not flow — no error, no warning, the smoother just receives nothing.

**Correct Makefile target:**
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args --remap cmd_vel:=/tumbller/cmd_vel_raw -p stamped:=true
```

[VERIFIED: codebase] [ASSUMED: `-p stamped:=true` is the Kilted teleop_twist_keyboard param name — verify against installed package before shipping]

---

## Finding 8: sim_bridge Subscribes to `Twist`, Not `TwistStamped`

From `sim_bridge_node.py` lines 231–236:
```python
self.create_subscription(
    Twist,
    "/tumbller/cmd_vel",
    self._cmd_vel_callback,
    _BEST_EFFORT_10,
)
```

The sim bridge still subscribes to `Twist` on `/tumbller/cmd_vel` and bypasses the smoother entirely. Two issues:
1. It subscribes to the smoother OUTPUT (`/tumbller/cmd_vel`), not the INPUT (`/tumbller/cmd_vel_raw`) — so it misses the teleop input if teleop is remapped to `_raw`.
2. It uses `Twist`, not `TwistStamped` — type mismatch if anything publishes `TwistStamped` on that topic.

This is a pre-existing inconsistency from before Phase 3 added the smoother chain. Phase 4 should note it but it is NOT in scope for this phase's requirements. Flag for Phase 5 or as a separate fix.

[VERIFIED: codebase]

---

## Finding 9: TF Tree — Complete Frame Map

Frames published by existing nodes:

| Frame edge | Publisher | Source file |
|------------|-----------|-------------|
| `odom → base_link` | serial_bridge (unconditional) | serial_bridge_node.py:396-404 |
| `odom → base_link` | sim_bridge (unconditional) | sim_bridge_node.py `_publish_tf` |
| `base_link → imu_link` | robot_state_publisher | tumbller.urdf.xacro:162-166 (fixed joint) |
| `base_link → ultrasonic_link` | robot_state_publisher | tumbller.urdf.xacro:169-173 (fixed joint) |
| `base_link → left_wheel_link` | robot_state_publisher | tumbller.urdf.xacro:144-149 (continuous joint) |
| `base_link → right_wheel_link` | robot_state_publisher | tumbller.urdf.xacro:151-159 (continuous joint) |

After EKF is added:
- `odom → base_link` must be published only by EKF node (bridges suppressed with `publish_tf: false`)
- `map → odom` must be published by static_transform_publisher for Phase 4 launch test

The slam_toolbox config confirms `odom_frame: odom`, `base_frame: base_link`, `map_frame: map` — matching the bridge frames.

[VERIFIED: codebase]

---

## EKF Design Decision

### Sensors to fuse

| Sensor | ROS2 topic | Fused fields | Rationale |
|--------|-----------|--------------|-----------|
| Wheel odometry | `/tumbller/odom` | `vx` (pos 6), `vyaw` (pos 11) | Twist populated by Phase 3; velocity fusion avoids double-integration |
| IMU | `/tumbller/imu/data` | `vyaw` from angular_velocity.z (pos 11) | Only safe yaw-rate signal; orientation encodes balance tilt, not heading |

### odom0_config (15-bool, state order: x,y,z,roll,pitch,yaw,vx,vy,vz,vroll,vpitch,vyaw,ax,ay,az)
```yaml
odom0_config: [false, false, false,
               false, false, false,
               true,  false, false,
               false, false, true,
               false, false, false]
```
Fuses: `vx` (position 6) and `vyaw` (position 11).

### imu0_config
```yaml
imu0_config: [false, false, false,
              false, false, false,
              false, false, false,
              false, false, true,
              false, false, false]
```
Fuses only: `vyaw` from `angular_velocity.z` (position 11). This is the yaw rate from gz.

### Key EKF parameters
```yaml
ekf_filter_node:
  ros__parameters:
    frequency: 20.0              # match sensor publish rate
    sensor_timeout: 0.1
    two_d_mode: true             # planar robot, ignore z/roll/pitch
    transform_time_offset: 0.0
    transform_timeout: 0.5
    publish_tf: true             # EKF owns odom→base_link TF
    map_frame: map
    odom_frame: odom
    base_link_frame: base_link
    world_frame: odom            # odom-only mode (no map→odom EKF instance needed)
    odom0: /tumbller/odom
    odom0_config: [false, false, false,
                   false, false, false,
                   true,  false, false,
                   false, false, true,
                   false, false, false]
    odom0_differential: false
    odom0_relative: false
    odom0_queue_size: 5
    imu0: /tumbller/imu/data
    imu0_config: [false, false, false,
                  false, false, false,
                  false, false, false,
                  false, false, true,
                  false, false, false]
    imu0_differential: false
    imu0_relative: false
    imu0_queue_size: 5
    imu0_remove_gravitational_acceleration: false   # not fusing linear accel
```

[CITED: github.com/cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml]

---

## Nav2 Localization Decision

**Decision:** slam_toolbox localization mode vs map_server-only

For Phase 4 (no hardware, no prior map):
- **Use `map_server` + `static_transform_publisher` identity `map → odom`**
- This satisfies NAV2-01: "all lifecycle nodes reach active state, no launch errors"
- The identity TF is wrong for navigation but correct for testing lifecycle startup

For Phase 6+ (live robot, after a mapping run):
- Replace static TF with slam_toolbox in localization mode
- Requires: `ros2 run slam_toolbox lifelong_slam_toolbox_node --ros-args -p serialized_map_filename:=<path>.posegraph`
- The `.posegraph` file is produced by slam_toolbox during mapping (NOT by `map_saver_cli`)

This distinction is critical: the slam_toolbox `use_map_saver: true` in the existing yaml produces a `.posegraph` for localization mode, while `map_saver_cli` produces a `.pgm` for `map_server`. Both are valid and serve different purposes.

---

## Implementation Guidance

### Files to Create

1. **`ros2_ws/src/tumbller_localization/`** (new ament_cmake package)
   - `config/ekf.yaml` — EKF config as shown above
   - `CMakeLists.txt`, `package.xml`

   Alternatively: add `config/ekf.yaml` to `tumbller_bringup` to avoid a new package. Recommend new package for clear separation.

2. **`ros2_ws/src/tumbller_bringup/launch/nav2.launch.py`** — starts:
   - `robot_localization ekf_node` with `params_file` pointing to `ekf.yaml`
   - `map_server` with the saved `.pgm`
   - `static_transform_publisher` identity `map → odom` (for Phase 4 test)
   - Nav2 lifecycle stack (planner, controller, behavior, bt_navigator, lifecycle_manager)

3. **`ros2_ws/src/tumbller_bringup/launch/teleop.launch.py`** — starts:
   - `teleop_twist_keyboard` with `cmd_vel:=/tumbller/cmd_vel_raw` and `stamped:=true`

4. **`Makefile` updates:**
   - Fix `drive` target: remap to `/tumbller/cmd_vel_raw`, add `-p stamped:=true`
   - Add `map-save` target: `ros2 run nav2_map_server map_saver_cli -f <output>`
   - Add `nav2` target: launches nav2.launch.py

### Bridge Changes Required

**`serial_bridge_node.py`:**
```python
# In __init__:
self.declare_parameter("publish_tf", True)
self._publish_tf_enabled = self.get_parameter("publish_tf").value

# In _handle_sensor_data, guard the sendTransform call:
if self._publish_tf_enabled:
    self._tf_broadcaster.sendTransform(tf_msg)
```

**`sim_bridge_node.py`:**
Same pattern in `__init__` and `_publish_tf()`.

In EKF-enabled launch files, pass `publish_tf: false` to both bridge nodes.

### Nav2 Parameter File

A minimal `nav2_params.yaml` for this robot must set:
- Controller plugin: `RegulatedPurePursuitController` (RPP) — REQUIREMENTS.md out-of-scope excludes DWB and MPPI
- Max velocity: `0.15 m/s` (matches velocity smoother limits from Phase 3)
- Costmap resolution: `0.05 m` (matches slam_toolbox map resolution)
- `use_sim_time: false` (live robot); expose as launch arg `True/False` for bag replay

### Bag Replay Validation

When replaying with `ros2 bag play --clock`:
- All nodes needing synchronized time must launch with `use_sim_time: true`
- The existing launch files hardcode `use_sim_time: False` — the new `nav2.launch.py` must accept `use_sim_time` as a launch argument

---

## Don't Hand-Roll

| Problem | Don't Build | Use Instead |
|---------|-------------|-------------|
| Sensor fusion | Custom Kalman filter | `robot_localization ekf_node` |
| Map persistence | Custom PGM writer | `nav2_map_server map_saver_cli` |
| Lifecycle orchestration | Manual node startup | `nav2_lifecycle_manager` |
| TF publishing from EKF | Bridge-internal TF broadcast | `robot_localization publish_tf: true` |
| Path planning | Custom A* | Nav2 NavFn or Smac planner (RPP for trajectory following) |

---

## Common Pitfalls

### Pitfall 1: Two Publishers on `odom → base_link`
**What goes wrong:** Bridge + EKF both publish the TF edge. TF tree flickers; slam_toolbox and Nav2 get inconsistent transforms. Odometry jumps between two competing estimates.
**Why it happens:** `robot_localization publish_tf: true` is the default. Bridge nodes unconditionally broadcast the same edge.
**How to avoid:** Add `publish_tf` param to both bridge nodes; set `false` in EKF-active launch files. Only the EKF sets `publish_tf: true`.
**Warning signs:** `ros2 run tf2_tools view_frames` shows `odom → base_link` with multiple publishers; TF tree unstable in Foxglove.

### Pitfall 2: Teleop Silent No-Flow
**What goes wrong:** Teleop appears to start, keyboard events trigger output, but the robot does not move. No error messages.
**Why it happens:** `teleop_twist_keyboard` emits `Twist`; the velocity smoother subscribes to `TwistStamped` when `enable_stamped_cmd_vel: True`. Type mismatch silently drops all messages.
**How to avoid:** Always launch teleop with `-p stamped:=true` in Kilted.
**Warning signs:** `ros2 topic echo /tumbller/cmd_vel_raw` shows no messages while pressing keys; `ros2 topic info /tumbller/cmd_vel_raw` shows publisher type mismatch.

### Pitfall 3: map→odom Missing for Nav2 Costmap
**What goes wrong:** Nav2 lifecycle nodes fail to activate or costmap is empty. Error: `Could not get transform from map to odom`.
**Why it happens:** `map_server` publishes `/map` but not the `map → odom` TF. With AMCL excluded, nothing provides this edge.
**How to avoid:** Add `static_transform_publisher map odom 0 0 0 0 0 0` for Phase 4 launch tests. Note: this is wrong for real navigation (Phase 6 uses slam_toolbox localization).
**Warning signs:** Nav2 lifecycle activation stalls at `planner_server`; costmap prints TF lookup failures.

### Pitfall 4: EKF Fusing IMU Orientation Instead of Only Angular Velocity
**What goes wrong:** EKF receives conflicting yaw signals — one from odometry cumulative yaw, one from IMU orientation which encodes tilt (not heading).
**Why it happens:** The IMU orientation.x field encodes balance tilt angle, not yaw. The large (9999) off-diagonal covariance on orientation Y and Z means the EKF should still reject them, but fusing orientation.x creates subtle tilt contamination in the planar estimate.
**How to avoid:** Set `imu0_config` to fuse ONLY `angular_velocity.z` (position 11). Leave all orientation positions false.
**Warning signs:** Robot heading drifts when tilted; EKF estimate diverges on inclines.

### Pitfall 5: Bag Replay Without `--clock` + `use_sim_time`
**What goes wrong:** EKF and Nav2 use wall-clock time; bag replays at 1× speed but message timestamps don't match wall clock. TF lookups in Nav2 fail because headers have old timestamps.
**Why it happens:** `use_sim_time: false` ignores `/clock`; bag messages have original recording timestamps.
**How to avoid:** Replay with `ros2 bag play --clock`; launch EKF/Nav2 nodes with `use_sim_time: true`.
**Warning signs:** TF errors mentioning "Lookup would require extrapolation" during replay.

### Pitfall 6: Bag Replay Rebroadcasts Recorded `odom → base_link`, Fighting the EKF
**What goes wrong:** If a bag contains `/tf`, replaying it rebroadcasts the bridge's recorded `odom → base_link` transforms at the original 20 Hz. The EKF simultaneously publishes the same edge. Two publishers on one TF edge — exactly the conflict Phase 4 is trying to eliminate — but this time from a replayed bag rather than a live bridge. The EKF-01 sole-publisher check fails.
**Why it happens:** `ros2 bag play` replays ALL recorded topics by default, including `/tf`. Most users record with `ros2 bag record -a`, which captures `/tf`.
**How to avoid:** Record validation bags with only the EKF input topics, never `/tf`:
```bash
ros2 bag record /tumbller/odom /tumbller/imu/data
```
Or on playback, explicitly exclude `/tf`:
```bash
ros2 bag play <bag> --topics /tumbller/odom /tumbller/imu/data
```
**Existing data collection node is safe:** `tumbller_data_collection/config/qos_overrides.yaml` lists only 5 topics (imu, odom, scan, battery, robot_state) — `/tf` is not recorded. Bags produced by this node are clean for EKF-01 validation.
**No hardware yet:** For Phase 4 validation (no robot), generate the source bag from the sim: `make sim` → record → replay.
**Warning signs:** `ros2 topic info /tf --verbose` shows two publishers during EKF replay; TF tree has duplicate `odom → base_link` edges.

---

## Validation Architecture

### Phase Requirements → Test Map

| Req ID | Behavior | Test Type | Automated Command | Notes |
|--------|----------|-----------|-------------------|-------|
| EKF-01 | EKF publishes `odom → base_link` as sole publisher on bag replay | Launch test | (1) `make sim` + `ros2 bag record /tumbller/odom /tumbller/imu/data -o ekf_test`; (2) `ros2 bag play ekf_test --clock --topics /tumbller/odom /tumbller/imu/data`; (3) `ros2 topic info /tf --verbose` | No `/tf` in bag; only EKF publishes the edge. Source bag from sim (no hardware). |
| NAV2-01 | Nav2 lifecycle nodes reach active state against static map | Launch test | `ros2 lifecycle list` shows all nodes active | Requires nav2.launch.py to be written first |
| SLAM-03 | map_saver_cli produces valid .pgm+.yaml; map_server reloads it | Integration | `ros2 run nav2_map_server map_saver_cli -f /tmp/test_map && ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=/tmp/test_map.yaml` | |
| SLAM-04 | Teleop publishes to cmd_vel chain with correct topic | Launch test | `ros2 topic info /tumbller/cmd_vel_raw` after teleop launch | Check stamped type match |

### Wave 0 Gaps

- [ ] `ros2_ws/src/tumbller_localization/config/ekf.yaml` — covers EKF-01
- [ ] `ros2_ws/src/tumbller_bringup/launch/nav2.launch.py` — covers NAV2-01
- [ ] `ros2_ws/src/tumbller_bringup/launch/teleop.launch.py` — covers SLAM-04
- [ ] `publish_tf` param in both bridge nodes — prerequisite for EKF-01

---

## Environment Availability

All required packages were provisioned in Phase 1 (INFRA-02). Verification from REQUIREMENTS.md: "Docker image updated to Ubuntu 24.04 with Nav2, slam_toolbox, robot_localization, and twist_mux packages."

| Dependency | Required By | Status | Notes |
|------------|------------|--------|-------|
| `ros-kilted-robot-localization` | EKF-01 | Provisioned Phase 1 | INFRA-02 |
| `ros-kilted-nav2-*` | NAV2-01 | Provisioned Phase 1 | INFRA-02 |
| `ros-kilted-teleop-twist-keyboard` | SLAM-04 | In CLAUDE.md tech stack | |
| `ros-kilted-slam-toolbox` | Existing | Provisioned Phase 1 | Already used |
| `ros-kilted-nav2-map-server` | SLAM-03 | Part of nav2 | |

No missing dependencies.

---

## Assumptions Log

| # | Claim | Section | Risk if Wrong |
|---|-------|---------|---------------|
| A1 | IMU Z-axis corresponds to robot yaw — MPU6050 gz raw is true yaw rate | Finding 3, EKF Design | EKF fuses wrong axis; heading estimate corrupted. Verify on hardware in Phase 5. |
| A2 | `-p stamped:=true` is the correct Kilted teleop_twist_keyboard parameter name for TwistStamped output | Finding 7 | Teleop still emits Twist; silent no-flow through smoother |
| A3 | Nav2 RPP controller is available as `nav2_regulated_pure_pursuit_controller` in Kilted | Nav2 Localization section | Must verify package name; controller_server won't load if name wrong |
| A4 | `static_transform_publisher` identity `map → odom` is sufficient for Nav2 lifecycle nodes to reach active state | Nav2 Localization section | Some Nav2 nodes may require non-identity TF or a valid costmap to activate |

---

## Open Questions

1. **`stamped:=true` param name for teleop_twist_keyboard in Kilted**
   - What we know: Phase 3 configured the smoother with `enable_stamped_cmd_vel: True`; teleop must emit `TwistStamped`
   - What's unclear: Whether the Kilted package uses `stamped` or a different param name
   - Recommendation: Verify with `ros2 run teleop_twist_keyboard teleop_twist_keyboard --help` inside Docker before finalizing the launch file

2. **EKF node name in Kilted: `ekf_node` vs `ekf_filter_node`**
   - What we know: Official template uses `ekf_filter_node` as the YAML namespace; the executable may differ
   - What's unclear: Whether Kilted uses `ekf_node` or `ekf_filter_node` as the executable name
   - Recommendation: Verify with `ros2 pkg executables robot_localization` inside Docker

3. **Nav2 minimum viable params for RPP controller lifecycle activation**
   - What we know: RPP is the correct controller; `max_velocity` should match smoother limits (0.15 m/s)
   - What's unclear: Whether lifecycle activation requires a valid costmap source or just valid params
   - Recommendation: Start with nav2 default params, override robot-specific values

---

## Sources

### Primary (HIGH confidence)
- Codebase: `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py` — TF broadcast, IMU fields, odom covariance
- Codebase: `ros2_ws/src/tumbller_sim/tumbller_sim/sim_bridge_node.py` — second TF publisher confirmed
- Codebase: `ros2_ws/src/tumbller_description/urdf/tumbller.urdf.xacro` — TF frame structure confirmed
- Codebase: `Makefile` — existing teleop target, topic remapping
- Codebase: `.planning/REQUIREMENTS.md` — AMCL exclusion, RPP selection, Phase 4 scope
- Codebase: `.planning/phases/03-ros2-pipeline-code/03-01-SUMMARY.md` — Phase 3 completion, smoother chain

### Secondary (MEDIUM confidence)
- [CITED: github.com/cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml] — official EKF template, param names, 15-bool array order

### Tertiary (LOW confidence / ASSUMED)
- A1–A4 in Assumptions Log above — all require hardware or Docker verification

---

## Metadata

**Confidence breakdown:**
- TF conflict finding: HIGH — directly verified in two source files
- IMU fusion recommendation: HIGH (safe subset) / ASSUMED (axis mapping)
- EKF config structure: MEDIUM (official template verified; exact values are starting points)
- Nav2 lifecycle: MEDIUM (architecture from docs; exact params need verification)
- Teleop pitfall: HIGH for the wrong-topic issue / ASSUMED for `stamped` param name

**Research date:** 2026-06-08
**Valid until:** 2026-07-08 (stable packages; 30-day window)
