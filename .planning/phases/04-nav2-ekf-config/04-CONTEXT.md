# Phase 4: Nav2 & EKF Config — Context
**Gathered:** 2026-06-08
**Status:** Ready for planning
**Mode:** Auto-generated

<domain>
## Phase Boundary and Goal

Configure EKF sensor fusion, the Nav2 lifecycle stack, map save/load, and teleop — all validated without the robot via bag replay and launch checks.

**Requirements in scope:** EKF-01, NAV2-01, SLAM-03, SLAM-04

**What is IN scope:**
- New `tumbller_localization` package (or config dir in `tumbller_bringup`) with `ekf.yaml` — EKF fuses wheel odom twist (vx + vyaw) and IMU angular_velocity.z (yaw rate)
- `publish_tf` parameter added to both `serial_bridge_node.py` and `sim_bridge_node.py` — set `false` in EKF-active launch files so the EKF becomes the sole `odom → base_link` publisher
- `ros2_ws/src/tumbller_bringup/launch/nav2.launch.py` — starts robot_localization EKF node, map_server (static .pgm), static_transform_publisher identity `map → odom`, and Nav2 lifecycle stack (planner, controller, behavior, bt_navigator, lifecycle_manager)
- `ros2_ws/src/tumbller_bringup/launch/teleop.launch.py` — teleop_twist_keyboard remapped to `/tumbller/cmd_vel_raw` with `stamped:=true`
- `Makefile` updates: fix `drive` target (wrong topic + missing `stamped`), add `map-save` target, add `nav2` target
- A minimal `nav2_params.yaml` for RPP controller, planner, and behavior servers

**What is OUT of scope:**
- PID tuning or any firmware changes (Phase 5)
- Physical hardware bring-up or Bluetooth testing (Phase 5)
- Live SLAM mapping runs with robot (Phase 6)
- Autonomous navigation testing with physical robot (Phase 7)
- slam_toolbox localization mode for production use (Phase 6 path — requires `.posegraph`)
- twist_mux priority arbitration (v2 requirement MUXR-01)
- sim_bridge cmd_vel subscription fix (pre-existing Twist vs TwistStamped issue — not in Phase 4 requirements)
</domain>

<decisions>
## Decisions

### Locked

**EKF sole publisher of `odom → base_link` (EKF-01):**
The `robot_localization` EKF node is the sole publisher of the `odom → base_link` TF edge. Both `serial_bridge_node.py` and `sim_bridge_node.py` currently publish this edge unconditionally. Both must gain a `publish_tf` parameter (default `True` for backwards compatibility in bridge-only launches). In EKF-active launch files (`nav2.launch.py`), both bridge nodes are launched with `publish_tf: false`. The EKF is configured with `publish_tf: true`. This is the only correct solution — two publishers of one TF edge causes flicker and inconsistent downstream transforms.

**EKF fuses velocity, not absolute pose (EKF-01):**
The EKF fuses `vx` and `vyaw` from `/tumbller/odom` (twist fields, populated by Phase 3), and `vyaw` from `/tumbller/imu/data` (angular_velocity.z only). Absolute pose (x, y, yaw) is NOT fused from odometry. Rationale: Phase 3 deliberately populated `odom.twist` with slip-honest covariances; velocity fusion avoids double-integration artifacts; absolute-pose fusion only makes sense with an external pose reference (GPS, map matching). `odom0_config` fuses positions 6 (vx) and 11 (vyaw) only.

**IMU: fuse only angular_velocity.z (EKF-01):**
The IMU `orientation` field in the bridge encodes balance tilt (rotation about X axis from Kalman filter), not heading. The orientation covariance has large (9999) values on Y and Z axes, and an in-code comment explicitly warns against trusting orientation for EKF until Phase 5 hardware confirmation. `imu0_config` fuses position 11 (vyaw from angular_velocity.z) only. `imu0_remove_gravitational_acceleration: false` (not fusing linear acceleration). `two_d_mode: true` suppresses z/roll/pitch from all estimates, protecting against the unresolved tilt-axis ambiguity.

**AMCL excluded — slam_toolbox localization mode for Phase 6+ (NAV2-01):**
AMCL requires `max_beams >= 2`; the HC-SR04 provides one beam. AMCL cannot be used on this robot (documented in REQUIREMENTS.md out-of-scope table). For Phase 4 launch validation, the `map → odom` edge is provided by a `static_transform_publisher` identity transform. slam_toolbox in localization mode is the Phase 6/7 production path (requires a `.posegraph` serialized map from a real mapping run).

**RPP is the locked controller (NAV2-01):**
The Nav2 controller is `RegulatedPurePursuitController` (RPP). DWB and MPPI are excluded per REQUIREMENTS.md: "DWB/MPPI controllers — MPPI has documented wobble on diff-drive; RPP is the right fit." The nav2_params.yaml must configure the controller_server with RPP.

**Teleop publishes to `/tumbller/cmd_vel_raw` (SLAM-04):**
After Phase 3, the cmd_vel chain is: upstream → `/tumbller/cmd_vel_raw` → velocity_smoother → `/tumbller/cmd_vel` → serial_bridge. Teleop must publish to the smoother input (`/tumbller/cmd_vel_raw`), not the smoother output. The existing Makefile `drive` target remaps to `/tumbller/cmd_vel` — this is wrong and must be fixed. The `teleop.launch.py` and updated `drive` Makefile target both remap to `/tumbller/cmd_vel_raw`.

**Teleop must emit TwistStamped (SLAM-04):**
The velocity smoother is configured with `enable_stamped_cmd_vel: True` (set in Phase 3). The smoother subscribes to `TwistStamped` on its input topic. `teleop_twist_keyboard` defaults to `Twist`. Without the `stamped:=true` parameter, data silently does not flow — no error, no warning. Both the launch file and Makefile target must include `-p stamped:=true`.

**map_saver_cli vs slam_toolbox serialize — two distinct mechanisms (SLAM-03):**
SLAM-03 requires the nav2_map_server path: `map_saver_cli` produces `.pgm` + `.yaml`; `map_server` reloads it. This is distinct from the slam_toolbox `use_map_saver: true` / `map_file_name` in the existing slam config, which produces `.posegraph` + `.data` for slam_toolbox localization mode. Both serve valid purposes; they must not be conflated in the plan.

### Claude's Discretion

**EKF package location:**
Whether to create a new `tumbller_localization` ament_cmake package or add `config/ekf.yaml` to `tumbller_bringup`. Either approach is valid. Creating a new package is cleaner separation; adding to `tumbller_bringup` avoids new boilerplate. Both are acceptable.

**Nav2 params tuning:**
Exact RPP controller parameters (lookahead distance, velocity, inflation radius) are starting values. `max_velocity: 0.15 m/s` must match the velocity smoother limit from Phase 3. Other params may use Nav2 defaults initially.

**`map → odom` TF identity pose:**
For Phase 4 validation, the identity transform `[0,0,0,0,0,0]` is the correct starting value. The pose does not matter for lifecycle activation testing.

**EKF process noise covariance:**
Starting values from the official ekf.yaml template are appropriate. These will be tuned on hardware in Phase 5.

**`use_sim_time` handling:**
New launch files should accept `use_sim_time` as a launch argument (default `false`) to support bag replay validation without modifying existing launch files.

### Deferred (OUT OF SCOPE)

- slam_toolbox localization mode for production navigation (Phase 6 — requires `.posegraph` from a real mapping run)
- Physical hardware testing of EKF estimate quality (Phase 5)
- PID tuning, Bluetooth bring-up (Phase 5)
- Autonomous navigation (Phase 7)
- twist_mux priority arbitration (v2 requirement MUXR-01/MUXR-02)
- sim_bridge `Twist` vs `TwistStamped` subscription fix (pre-existing, out of Phase 4 requirements scope)
- Nav2 autonomous navigation validation (Phase 7: NAV2-02, NAV2-03)
</decisions>

<code_context>
## Key Existing File State and What Needs Changing

### `serial_bridge_node.py` — add `publish_tf` parameter
File: `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py`

**Current state:** TF broadcast at lines 396–404 is unconditional. `_tf_broadcaster.sendTransform(tf_msg)` fires on every SENSOR_DATA frame at 20 Hz with `frame_id="odom"` and `child_frame_id="base_link"`.

**Must add:**
```python
# In __init__, after existing parameter declarations:
self.declare_parameter("publish_tf", True)
self._publish_tf_enabled = self.get_parameter("publish_tf").value

# In _handle_sensor_data, guard the existing sendTransform call:
if self._publish_tf_enabled:
    self._tf_broadcaster.sendTransform(tf_msg)
```
The `publish_tf` parameter defaults to `True` so existing bridge-only launch files (tumbller.launch.py, slam.launch.py) continue to work without modification. Only nav2.launch.py passes `publish_tf: false`.

### `sim_bridge_node.py` — add `publish_tf` parameter
File: `ros2_ws/src/tumbller_sim/tumbller_sim/sim_bridge_node.py`

**Current state:** `_publish_tf()` calls `self._tf_broadcaster.sendTransform(tf_msg)` unconditionally (called from `_tick()` every timer period). Same `odom → base_link` edge as serial_bridge.

**Must add:**
Same pattern as serial_bridge — `declare_parameter("publish_tf", True)` in `__init__`, guard in `_publish_tf()`.

### `Makefile` — fix `drive` target, add map-save and nav2 targets
File: `Makefile`

**Current `drive` target (line 74) — WRONG:**
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args --remap cmd_vel:=/tumbller/cmd_vel
```
Problems: (1) publishes to smoother output, not input; (2) emits Twist, smoother expects TwistStamped.

**Must change to:**
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args --remap cmd_vel:=/tumbller/cmd_vel_raw -p stamped:=true
```

**Must add `map-save` target:**
```bash
map-save:
    . ros2_ws/install/setup.bash && \
    ros2 run nav2_map_server map_saver_cli -f $(MAP_PATH)
```
With `MAP_PATH ?= /tmp/tumbller_map` as a new Makefile variable.

**Must add `nav2` target:**
```bash
nav2:
    . ros2_ws/install/setup.bash && \
    ros2 launch tumbller_bringup nav2.launch.py map:=$(MAP_PATH).yaml
```

### New: `ekf.yaml` — create in tumbller_localization or tumbller_bringup
**Sensors and config as specified in RESEARCH.md EKF Design Decision section.**
Key points:
- `frequency: 20.0` (match 20 Hz sensor rate)
- `two_d_mode: true`
- `world_frame: odom` (no map→odom EKF instance; slam_toolbox handles that in Phase 6)
- `publish_tf: true` (EKF owns the TF edge)
- `odom0: /tumbller/odom` with velocity-only config
- `imu0: /tumbller/imu/data` with angular_velocity.z only

### New: `nav2.launch.py` — create in tumbller_bringup/launch/
Nodes to start:
1. `robot_localization` EKF node (`ekf_node` or `ekf_filter_node` — verify executable name in Docker)
2. `map_server` from nav2_map_server — loads `map_yaml_file` launch argument
3. `static_transform_publisher` — identity `map → odom` for Phase 4 launch test
4. Nav2 nodes: `planner_server`, `controller_server`, `behavior_server`, `bt_navigator`
5. `lifecycle_manager_navigation` — manages all Nav2 lifecycle nodes

Both bridge nodes passed `publish_tf: false` via this launch file (either by including tumbller.launch.py with overrides, or by launching bridge node directly with the parameter set).

### New: `teleop.launch.py` — create in tumbller_bringup/launch/
Single node:
```python
Node(
    package='teleop_twist_keyboard',
    executable='teleop_twist_keyboard',
    name='teleop_twist_keyboard',
    remappings=[('cmd_vel', '/tumbller/cmd_vel_raw')],
    parameters=[{'stamped': True}],
    output='screen',
    prefix='xterm -e',  # or omit and run in terminal
)
```

### New: `nav2_params.yaml` — Nav2 minimal param file
Location: `ros2_ws/src/tumbller_bringup/params/nav2_params.yaml`
Required sections:
- `controller_server`: RPP plugin, `max_robot_speed: 0.15`, `min_robot_speed: 0.05`
- `planner_server`: NavFn or Smac planner plugin
- `behavior_server`: default spin/backup behaviors
- `bt_navigator`: default BT XML
- `lifecycle_manager_navigation`: node_names list (all Nav2 nodes)
</code_context>

<specifics>
## Implementation Hints

**EKF executable name (verify before writing launch file):**
Inside the Docker container, run:
```bash
ros2 pkg executables robot_localization
```
This will show `ekf_node`, `ukf_node`, or `ekf_filter_node`. The YAML namespace uses `ekf_filter_node` as the node name regardless of executable name. The launch file must use the correct `executable` field.

**Teleop stamped param verification:**
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --help
```
Look for `stamped` parameter. If the param is named differently (e.g., `publish_stamped_twist`), update accordingly.

**EKF node namespace pattern (Kilted):**
```python
Node(
    package='robot_localization',
    executable='ekf_node',         # verify executable name
    name='ekf_filter_node',
    parameters=[ekf_config_path, {'use_sim_time': use_sim_time}],
    output='screen',
)
```

**publish_tf parameter in bridge — guard pattern:**
Add after existing `declare_parameter` calls; do not change the default. Guard is a single `if`:
```python
if self._publish_tf_enabled:
    self._tf_broadcaster.sendTransform(tf_msg)
```

**static_transform_publisher for map→odom:**
```python
Node(
    package='tf2_ros',
    executable='static_transform_publisher',
    name='map_to_odom_publisher',
    arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
    output='screen',
)
```

**Nav2 lifecycle_manager node_names must match exactly the node names in nav2_params.yaml.**
Mismatch between lifecycle manager's node_names list and actual node names causes silent activation failure.

**use_sim_time launch argument pattern:**
```python
use_sim_time_arg = DeclareLaunchArgument(
    'use_sim_time',
    default_value='false',
    description='Use simulation time (for bag replay)',
)
use_sim_time = LaunchConfiguration('use_sim_time')
```
Pass as `{'use_sim_time': use_sim_time}` to all node parameter lists.

**map_server yaml_filename parameter:**
```python
Node(
    package='nav2_map_server',
    executable='map_server',
    name='map_server',
    parameters=[{
        'yaml_filename': LaunchConfiguration('map'),
        'use_sim_time': use_sim_time,
    }],
    output='screen',
)
```
The `map` launch argument takes the path to the `.yaml` file produced by `map_saver_cli`.

**Validation: check TF sole-publisher after launch:**
```bash
ros2 run tf2_tools view_frames
# Check odom→base_link has one publisher
ros2 topic echo /tf --field transforms[0].header.frame_id
```

**Validation: check Nav2 lifecycle node states:**
```bash
ros2 lifecycle list /map_server
ros2 lifecycle list /planner_server
ros2 lifecycle list /controller_server
```
All should show state `active` after lifecycle_manager brings them up.
</specifics>

<deferred>
## Out of Scope for Phase 4

- Physical hardware testing of EKF estimate quality — requires a running robot (Phase 5)
- PID balance tuning (`angle_zero`, `KP_BALANCE`, `KD_BALANCE`) — Phase 5
- HC-05 Bluetooth AT mode configuration and baud rate setup — Phase 5
- Serial bridge auto-reconnect behavior — Phase 5
- SLAM mapping runs with live robot — Phase 6 (SLAM-01, SLAM-02)
- slam_toolbox localization mode with `.posegraph` — Phase 6/7 production path
- Autonomous navigation to RViz goal poses — Phase 7 (NAV2-02)
- Forward collision avoidance with `collision_monitor` — Phase 7 (NAV2-03)
- twist_mux priority arbitration — v2 (MUXR-01, MUXR-02)
- CMD_SET_PID live tuning interface — v2 (TUNE-01, TUNE-02)
- sim_bridge `Twist` vs `TwistStamped` subscription inconsistency — pre-existing, out of scope for Phase 4 requirements; flag for cleanup
</deferred>
