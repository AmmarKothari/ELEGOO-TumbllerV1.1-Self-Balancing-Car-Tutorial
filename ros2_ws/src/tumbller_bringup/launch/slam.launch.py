from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    # Get package directories
    pkg_bringup = get_package_share_directory('tumbller_bringup')
    pkg_slam = get_package_share_directory('tumbller_slam')
    pkg_slam_toolbox = get_package_share_directory('slam_toolbox')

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

    # Include main tumbller launch file
    tumbller_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, 'launch', 'tumbller.launch.py')
        ),
        launch_arguments={
            'port': LaunchConfiguration('port'),
            'baud_rate': LaunchConfiguration('baud_rate'),
        }.items(),
    )

    # Include SLAM Toolbox launch file
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_slam_toolbox, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'params_file': os.path.join(
                pkg_slam, 'config', 'mapper_params_online_async.yaml'
            ),
            'use_sim_time': 'false',
        }.items(),
    )

    return LaunchDescription([
        port_arg,
        baud_arg,
        tumbller_launch,
        slam_launch,
    ])
