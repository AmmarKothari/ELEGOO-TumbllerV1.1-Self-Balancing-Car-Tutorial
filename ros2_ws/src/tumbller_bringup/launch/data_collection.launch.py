from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, ExpandUserDir
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Get package directories
    pkg_bringup = get_package_share_directory('tumbller_bringup')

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
    output_dir_arg = DeclareLaunchArgument(
        'output_dir',
        default_value='~/tumbller_bags',
        description='Directory to store rosbag2 recordings'
    )

    # Include SLAM launch file (which includes main tumbller launch)
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'slam.launch.py')
        ),
        launch_arguments={
            'port': LaunchConfiguration('port'),
            'baud_rate': LaunchConfiguration('baud_rate'),
        }.items(),
    )

    # Data Collection bag_record node
    bag_record_node = Node(
        package='tumbller_data_collection',
        executable='bag_record',
        name='bag_record',
        parameters=[{
            'output_dir': LaunchConfiguration('output_dir'),
            'bag_prefix': 'tumbller_run',
        }],
        output='screen',
    )

    return LaunchDescription([
        port_arg,
        baud_arg,
        output_dir_arg,
        slam_launch,
        bag_record_node,
    ])
