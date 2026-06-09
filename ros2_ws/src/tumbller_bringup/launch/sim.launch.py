"""Launch the full Tumbller simulation stack — no serial port needed.

Starts:
  - robot_state_publisher  (URDF from tumbller_description)
  - sim_bridge             (hardware-free physics sim, tumbller_sim)
  - foxglove_bridge        (WebSocket visualisation on :8765)
  - slam_toolbox           (async SLAM, using tumbller_slam config)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro
import os


def generate_launch_description():
    pkg_desc         = get_package_share_directory('tumbller_description')
    pkg_slam         = get_package_share_directory('tumbller_slam')

    xacro_file       = os.path.join(pkg_desc, 'urdf', 'tumbller.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    obstacle_arg = DeclareLaunchArgument(
        'obstacle_range_m',
        default_value='0.0',
        description='Simulated obstacle distance in metres (0 = none)',
    )

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
        output='screen',
    )

    sim_bridge = Node(
        package='tumbller_sim',
        executable='sim_bridge',
        name='sim_bridge',
        parameters=[{
            'obstacle_range_m': LaunchConfiguration('obstacle_range_m'),
        }],
        output='screen',
    )

    foxglove = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        parameters=[{
            'port': 8765,
            'address': '0.0.0.0',
            'send_buffer_limit': 10000000,
            'use_compression': False,
        }],
        output='screen',
    )

    slam = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        parameters=[
            os.path.join(pkg_slam, 'config', 'mapper_params_online_async.yaml'),
            {'use_sim_time': False},
        ],
        output='screen',
    )

    # Velocity smoother: mirrors tumbller.launch.py chain so make drive works with sim.
    # teleop → TwistStamped → /tumbller/cmd_vel_raw → smoother → /tumbller/cmd_vel → sim_bridge
    smoother = Node(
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

    return LaunchDescription([
        obstacle_arg,
        rsp,
        sim_bridge,
        foxglove,
        smoother,
        slam,
    ])
