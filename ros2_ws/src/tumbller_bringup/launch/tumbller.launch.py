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

    return LaunchDescription([
        port_arg,
        baud_arg,
        rsp_node,
        serial_bridge_node,
        foxglove_node,
    ])
