# Teleop launch: publishes TwistStamped to /tumbller/cmd_vel_raw (smoother input).
# The velocity smoother (in tumbller.launch.py) then outputs to /tumbller/cmd_vel.
# stamped:=true required because the smoother has enable_stamped_cmd_vel: True (Phase 3).
#
# TODO: verify param name inside Docker with:
#   ros2 run teleop_twist_keyboard teleop_twist_keyboard --help 2>&1 | grep -i stamp
# Expected param name: "stamped". If it differs, update parameters below and Makefile drive target.
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    teleop_node = Node(
        package='teleop_twist_keyboard',
        executable='teleop_twist_keyboard',
        name='teleop_twist_keyboard',
        remappings=[('cmd_vel', '/tumbller/cmd_vel_raw')],
        parameters=[{'stamped': True}],
        output='screen',
    )

    return LaunchDescription([
        teleop_node,
    ])
