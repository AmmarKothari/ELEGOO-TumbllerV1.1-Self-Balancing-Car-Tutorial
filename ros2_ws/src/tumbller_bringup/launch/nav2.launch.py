"""Nav2 lifecycle launch — EKF node + Nav2 stack (map_server, planner, controller,
behavior, bt_navigator) + lifecycle_manager.

Note: nav2.launch.py does not include tumbller.launch.py or sim.launch.py.
Run the hardware bridge or sim separately; set publish_tf:=false on the bridge node
when running alongside this launch file to avoid two publishers on odom→base_link.
Phase 5 will wire the full hardware stack.

The identity map→odom static TF is required for Phase 4 lifecycle testing.
Without AMCL and without slam_toolbox localization mode, nothing publishes
map→odom. Nav2 costmaps require this transform to activate planner_server.
Replace with slam_toolbox localization mode in Phase 6.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_bringup = get_package_share_directory('tumbller_bringup')

    ekf_config_path  = os.path.join(pkg_bringup, 'config', 'ekf.yaml')
    nav2_params_path = os.path.join(pkg_bringup, 'config', 'nav2_params.yaml')

    # Declare launch arguments
    map_arg = DeclareLaunchArgument(
        'map',
        default_value='',
        description='Path to map .yaml file produced by map_saver_cli'
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time (set true when replaying rosbags with --clock)'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

    # 1. robot_localization EKF node (EKF-01)
    # TODO: verify executable name inside Docker with:
    #   ros2 pkg executables robot_localization
    # Expected: ekf_node (Kilted) or ekf_filter_node (older distros).
    # The node name must match the YAML namespace (ekf_filter_node).
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config_path, {'use_sim_time': use_sim_time}],
        output='screen',
    )

    # 2. map_server (SLAM-03, NAV2-01)
    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[nav2_params_path, {
            'yaml_filename': LaunchConfiguration('map'),
            'use_sim_time': use_sim_time,
        }],
        output='screen',
    )

    # 3. Identity map→odom static TF (required for Nav2 costmap activation)
    map_to_odom_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        output='screen',
    )

    # 4. planner_server
    planner_server_node = Node(
        package='nav2_planner',
        executable='planner_server',
        name='planner_server',
        parameters=[nav2_params_path, {'use_sim_time': use_sim_time}],
        output='screen',
    )

    # 5. controller_server
    controller_server_node = Node(
        package='nav2_controller',
        executable='controller_server',
        name='controller_server',
        parameters=[nav2_params_path, {'use_sim_time': use_sim_time}],
        output='screen',
    )

    # 6. behavior_server
    behavior_server_node = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        name='behavior_server',
        parameters=[nav2_params_path, {'use_sim_time': use_sim_time}],
        output='screen',
    )

    # 7. bt_navigator
    bt_navigator_node = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        name='bt_navigator',
        parameters=[nav2_params_path, {'use_sim_time': use_sim_time}],
        output='screen',
    )

    # 8. lifecycle_manager — manages Nav2 lifecycle nodes (NOT the EKF node,
    #    which is a regular ROS2 node, not a lifecycle node).
    #    node_names must exactly match the name= fields of nodes 2,4,5,6,7 above.
    #    autostart=false when map:="" so map_server fails cleanly instead of
    #    triggering a cascade lifecycle teardown of all Nav2 nodes (WR-03).
    map_provided = PythonExpression(["'", LaunchConfiguration('map'), "' != ''"])
    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        parameters=[nav2_params_path, {
            'use_sim_time': use_sim_time,
            'autostart': map_provided,
        }],
        output='screen',
    )

    return LaunchDescription([
        map_arg,
        use_sim_time_arg,
        ekf_node,
        map_server_node,
        map_to_odom_tf,
        planner_server_node,
        controller_server_node,
        behavior_server_node,
        bt_navigator_node,
        lifecycle_manager_node,
    ])
