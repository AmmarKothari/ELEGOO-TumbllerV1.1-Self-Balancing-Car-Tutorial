---
phase: 04-nav2-ekf-config
reviewed: 2026-06-08T00:00:00Z
depth: deep
files_reviewed: 7
files_reviewed_list:
  - ros2_ws/src/tumbller_bringup/config/ekf.yaml
  - ros2_ws/src/tumbller_bringup/config/nav2_params.yaml
  - ros2_ws/src/tumbller_bringup/launch/nav2.launch.py
  - ros2_ws/src/tumbller_bringup/launch/teleop.launch.py
  - ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py
  - ros2_ws/src/tumbller_sim/tumbller_sim/sim_bridge_node.py
  - Makefile
findings:
  critical: 0
  warning: 4
  info: 2
  total: 6
status: issues_found
---

# Phase 4: Code Review Report

**Reviewed:** 2026-06-08
**Depth:** deep
**Files Reviewed:** 7
**Status:** issues_found

## Summary

Phase 4 delivers the EKF config, Nav2 lifecycle launch, teleop launch, `publish_tf` gate on both bridge nodes, and Makefile targets for map-save, nav2, record-ekf, and replay-ekf. The architecture is well-reasoned and the EKF fusion arrays are correct. No Critical issues were found. Four Warnings and two Info items are identified:

- The most impactful issue is **`make sim` + `make drive` produces no robot motion**: `sim.launch.py` has no velocity smoother, and `sim_bridge_node.py` subscribes to plain `Twist` on `/tumbller/cmd_vel`, but `make drive` and `teleop.launch.py` publish `TwistStamped` to `/tumbller/cmd_vel_raw`. There is no bridge between those two — the robot is silently uncontrollable in simulation via the standard teleop path. The plan explicitly defers this as pre-existing, but the plan's success criterion "make drive and docker-compose drive service both remap cmd_vel to /tumbller/cmd_vel_raw with -p stamped:=true" is satisfied only for the `run` (hardware + smoother) path, not the sim path.
- `nav2_params.yaml` has no `local_costmap` or `global_costmap` sections; Nav2 Kilted uses built-in defaults but the costmap defaults do not include `robot_radius` or a real footprint, which will produce an unusable costmap at Phase 6. This is deferred per plan anti-goals but warrants a Warning with a fix template.
- `map.default_value=''` with `autostart:true` causes `map_server` to fail configure if nav2.launch.py is invoked without the `map:=` argument. The lifecycle_manager will then tear down all Nav2 nodes. This is a silent foot-gun for any `ros2 launch … nav2.launch.py` invocation without the argument.
- `min_y_velocity_threshold: 0.5` is anomalously high (the Nav2 default is 0.001 m/s). For a diff-drive robot this parameter controls when the controller considers the y velocity negligible enough to allow progress checks to pass. Setting it to 0.5 means the controller is nearly always satisfied on y, which is harmless but misleading and may mask real configuration errors.

The EKF arrays are confirmed correct: `odom0_config[6]=vx=true`, `odom0_config[11]=vyaw=true`, all absolute-pose positions false; `imu0_config[11]=vyaw=true`, all others false.

The `publish_tf` gate in both bridge nodes is correct: `self._pub_odom.publish(odom)` is always called; only `self._tf_broadcaster.sendTransform(tf_msg)` is gated (serial_bridge_node.py:486 vs 497–498; sim_bridge_node.py `_publish_odom` always called, `_publish_tf:442–443` gated). The lifecycle manager `node_names` list exactly matches the five node `name=` fields in nav2.launch.py. docker-compose drive service is correctly fixed. setup.py includes `config/*.yaml` glob.

---

## Warnings

### WR-01: `make sim` + `make drive` produces silent no-op — sim has no velocity smoother and type mismatch

**File:** `Makefile:79–80` and `ros2_ws/src/tumbller_bringup/launch/sim.launch.py:75–81`
**Issue:** The `make drive` target (and `teleop.launch.py`) publishes `TwistStamped` to `/tumbller/cmd_vel_raw`. `sim_bridge_node.py` subscribes to plain `Twist` on `/tumbller/cmd_vel` (sim_bridge_node.py:235–240). `sim.launch.py` starts no velocity smoother — there is no node that (a) subscribes to `/tumbller/cmd_vel_raw`, (b) converts `TwistStamped` → `Twist`, and (c) republishes to `/tumbller/cmd_vel`. The Makefile `help` text explicitly claims `make drive` works "alongside sim or run". In the sim path it silently does nothing. The robot will not respond to keyboard input.

The plan acknowledges this as a pre-existing inconsistency deferred to cleanup, but the Phase 4 success criterion "make drive … remaps to /tumbller/cmd_vel_raw with -p stamped:=true" is only fulfilled for the `run` (hardware + smoother) path. Any Phase 5 EKF validation that uses `make sim` + `make drive` together will fail silently.

**Fix:** Either (a) add a `velocity_smoother` node to `sim.launch.py` using the same configuration as `tumbller.launch.py` lines 68–93, or (b) add a separate `make sim-drive` target that publishes `Twist` directly to `/tumbller/cmd_vel` and update the help text accordingly. Option (a) is preferable for sim/hardware parity:

```python
# sim.launch.py — add after sim_bridge node
smoother_node = Node(
    package='nav2_velocity_smoother',
    executable='velocity_smoother',
    name='velocity_smoother',
    parameters=[{
        'smoothing_frequency': 20.0,
        'scale_velocities': False,
        'feedback': 'OPEN_LOOP',
        'max_velocity': [0.15, 0.0, 0.5],
        'min_velocity': [-0.15, 0.0, -0.5],
        'max_accel': [0.5, 0.0, 1.0],
        'max_decel': [-0.5, 0.0, -1.0],
        'deadband_velocity': [0.0, 0.0, 0.0],
        'velocity_timeout': 1.0,
        'enable_stamped_cmd_vel': True,
    }],
    remappings=[
        ('cmd_vel', '/tumbller/cmd_vel_raw'),
        ('smoothed_cmd_vel', '/tumbller/cmd_vel'),
    ],
    output='screen',
)
```

---

### WR-02: Missing `local_costmap` and `global_costmap` sections — Nav2 navigation will be non-functional at Phase 6

**File:** `ros2_ws/src/tumbller_bringup/config/nav2_params.yaml` (entire file)
**Issue:** `nav2_params.yaml` contains `map_server`, `planner_server`, `controller_server`, `behavior_server`, `bt_navigator`, and `lifecycle_manager_navigation`, but has no `local_costmap` or `global_costmap` sections. Both `planner_server` (NavFn) and `controller_server` (RPP) require costmap servers to function. In Nav2 Kilted, `costmap_2d` defaults will apply, but the default `plugins` include inflation and voxel layers that require sensor topic configuration, and the default `robot_radius` of 0.1 m may not reflect the actual robot footprint. The RPP controller's collision detection (`use_collision_detection: false` at line 52) is already disabled, so costmap errors will not cause an immediate crash — but path planning will produce degenerate results.

The plan anti-goals explicitly exclude "costmap tuning, inflation radius adjustments" as Phase 6/7 scope. However, the omission of even a minimal skeleton with `robot_radius` means Phase 6 will need to add these sections from scratch under time pressure.

**Fix:** Add minimal costmap skeletons to `nav2_params.yaml`. These are not tuning parameters — they are required structural declarations that Nav2 will not function correctly without:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 5.0
      publish_frequency: 2.0
      global_frame: odom
      robot_base_frame: base_link
      use_sim_time: false
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      robot_radius: 0.12        # ~120 mm — tumbller is ~100 mm wide; add margin
      plugins: ["obstacle_layer", "inflation_layer"]
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: true
        observation_sources: scan
        scan:
          topic: /tumbller/scan
          max_obstacle_height: 2.0
          clearing: true
          marking: true
          data_type: "LaserScan"
          raytrace_max_range: 3.0
          raytrace_min_range: 0.0
          obstacle_max_range: 2.5
          obstacle_min_range: 0.0
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.25
      always_send_full_costmap: true

global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 1.0
      publish_frequency: 1.0
      global_frame: map
      robot_base_frame: base_link
      use_sim_time: false
      robot_radius: 0.12
      resolution: 0.05
      track_unknown_space: true
      plugins: ["static_layer", "obstacle_layer", "inflation_layer"]
      static_layer:
        plugin: "nav2_costmap_2d::StaticLayer"
        map_subscribe_transient_local: true
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: true
        observation_sources: scan
        scan:
          topic: /tumbller/scan
          max_obstacle_height: 2.0
          clearing: true
          marking: true
          data_type: "LaserScan"
          raytrace_max_range: 3.0
          raytrace_min_range: 0.0
          obstacle_max_range: 2.5
          obstacle_min_range: 0.0
      inflation_layer:
        plugin: "nav2_costmap_2d::InflationLayer"
        cost_scaling_factor: 3.0
        inflation_radius: 0.25
      always_send_full_costmap: true
```

---

### WR-03: `map` launch argument defaults to `""` — bare `ros2 launch nav2.launch.py` silently kills the entire Nav2 stack

**File:** `ros2_ws/src/tumbller_bringup/launch/nav2.launch.py:29–33`
**Issue:** The `map` argument defaults to `default_value=''`. When `nav2.launch.py` is invoked without `map:=<path>` (e.g., bare `ros2 launch tumbller_bringup nav2.launch.py`), `map_server` receives `yaml_filename: ""`. With `autostart: true` in `lifecycle_manager_navigation`, `map_server` fails at the configure stage because it cannot open the file. The lifecycle manager then either stalls or tears down all managed nodes. No error is surfaced to the user other than a timeout in the lifecycle manager log.

The `make nav2` target always passes `map:=$(MAP_PATH).yaml`, so the normal operational path is protected. But direct `ros2 launch` invocations — common during development — will silently fail.

**Fix:** Either add a require-or-fail guard in the launch file, or document the failure mode more explicitly. A Python-level guard is the most robust:

```python
# nav2.launch.py — replace the map argument declaration with:
from launch.conditions import LaunchConfigurationNotEquals  # not needed; use substitution
# Simplest: change the description to make the requirement explicit, and add a warning node
map_arg = DeclareLaunchArgument(
    'map',
    default_value='',
    description='REQUIRED: Path to map .yaml produced by map_saver_cli. '
                 'Example: ros2 launch tumbller_bringup nav2.launch.py map:=/tmp/tumbller_map.yaml'
)
```

Alternatively, check in `generate_launch_description()` and raise:
```python
import sys
# After parsing map arg — not directly possible in launch Python without OpaqueFunction,
# but you can add a log warning unconditionally:
from launch.actions import LogInfo
map_warn = LogInfo(
    msg='WARNING: map arg is empty — map_server will fail to configure. '
        'Pass map:=<path.yaml> or use "make nav2 MAP_PATH=..."'
)
```

---

### WR-04: `min_y_velocity_threshold: 0.5` is anomalously high — likely a copy-paste error from a holonomic robot config

**File:** `ros2_ws/src/tumbller_bringup/config/nav2_params.yaml:22`
**Issue:** `min_y_velocity_threshold` is set to `0.5` m/s. The Nav2 default is `0.001` m/s. This parameter controls the minimum y-velocity magnitude that the controller server considers "non-zero" when checking whether the robot is making progress. For a differential-drive robot, `y_velocity` from odometry is always zero, so setting this to 0.5 effectively means "never consider y-velocity when evaluating progress" — which is technically correct for a diff-drive robot, but the value is semantically wrong and will confuse anyone reading the config. The correct approach for a diff-drive robot is to leave this at the default `0.001` (very small), not inflate it to `0.5`. The anomalously large value suggests the value was copied from a holonomic robot template.

**Fix:**
```yaml
# controller_server ros__parameters:
min_y_velocity_threshold: 0.001   # diff-drive: y velocity is always ~0; use default
```

---

## Info

### IN-01: `nav2.launch.py` docstring instructs `publish_tf:=false` but no existing launch file exposes this as a composable argument

**File:** `ros2_ws/src/tumbller_bringup/launch/nav2.launch.py:5–7`
**Issue:** The module docstring says "Run the hardware bridge or sim separately; set `publish_tf:=false` on the bridge node when running alongside this launch file." Neither `tumbller.launch.py` nor `sim.launch.py` exposes a top-level `publish_tf` launch argument that can be overridden on the command line (they hard-code `publish_tf` to its default `True` by not setting it). This means the documented procedure — run bridge separately with `publish_tf:=false` — requires either modifying the other launch files or knowing the exact `--ros-args -p serial_bridge:publish_tf:=false` form. The gap will need to be closed in Phase 5 when the full composed launch is wired. Document it as a Phase 5 TODO.

**Fix:** Add a TODO comment in the nav2.launch.py docstring or in the bridge launch files:
```python
# tumbller.launch.py / sim.launch.py — add this parameter to the serial_bridge / sim_bridge Node():
# parameters=[{
#     'publish_tf': LaunchConfiguration('publish_tf'),  # TODO Phase 5: default False when nav2 co-launched
# }],
```

---

### IN-02: `ekf_node` executable name is unverified — TODO comment documents this but it blocks Phase 5 bringup

**File:** `ros2_ws/src/tumbller_bringup/launch/nav2.launch.py:43–48`
**Issue:** The launch file uses `executable='ekf_node'` with an explicit TODO comment acknowledging this may need to be `ekf_filter_node` in Kilted. The plan's Task 5 CHECK 1 is a human-gate step to verify this inside Docker. The TODO is correct, but if this is not resolved before Phase 5 bring-up, the EKF node will fail to start with `PackageExecutableNotFound` and the entire nav2.launch.py will fail silently or error.

**Fix:** Resolve in Phase 5 Task 5 CHECK 1 as planned. For robustness, verify and lock the correct executable name before merging the Phase 5 launch composition:
```bash
# Inside the Docker container:
ros2 pkg executables robot_localization
# Expected in Kilted: ekf_node (Kilted renamed from ekf_filter_node)
# Update nav2.launch.py line 49 accordingly and remove the TODO.
```

---

_Reviewed: 2026-06-08_
_Reviewer: Claude (gsd-code-reviewer)_
_Depth: deep_
