from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro
import os


def generate_launch_description():
    # Get package directories
    pkg_desc = get_package_share_directory('tumbller_description')
    xacro_file = os.path.join(pkg_desc, 'urdf', 'tumbller.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    # Declare launch arguments
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyUSB0',
        description='Serial port for hardware interface'
    )
    baud_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='115200',
        description='Baud rate for serial communication'
    )

    # Robot State Publisher node
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False
        }],
        output='screen',
    )

    # Hardware Interface Serial Bridge node
    serial_bridge_node = Node(
        package='tumbller_hardware_interface',
        executable='serial_bridge',
        name='serial_bridge',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baud_rate': LaunchConfiguration('baud_rate'),
        }],
        output='screen',
    )

    # Foxglove Bridge node for visualization
    foxglove_node = Node(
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

    # Velocity smoother: upstream publishers send to /tumbller/cmd_vel_raw (TwistStamped),
    # smoother outputs smoothed TwistStamped to /tumbller/cmd_vel → serial_bridge.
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
            # In Kilted, enable_stamped_cmd_vel defaults to true — emit TwistStamped.
            # Set explicitly to document intent and guard against default changes.
            'enable_stamped_cmd_vel': True,
        }],
        remappings=[
            # smoother subscribes to its input as 'cmd_vel'; remap to raw topic
            ('cmd_vel', '/tumbller/cmd_vel_raw'),
            # smoother publishes smoothed output as 'smoothed_cmd_vel'; remap to bridge input
            ('smoothed_cmd_vel', '/tumbller/cmd_vel'),
        ],
        output='screen',
    )

    return LaunchDescription([
        port_arg,
        baud_arg,
        rsp_node,
        serial_bridge_node,
        foxglove_node,
        smoother_node,
    ])
