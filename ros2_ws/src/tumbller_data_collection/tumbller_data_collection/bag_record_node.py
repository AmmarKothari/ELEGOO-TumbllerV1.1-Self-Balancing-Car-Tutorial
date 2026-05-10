"""ROS2 node that manages rosbag2 recording of all Tumbller topics."""
import os
import subprocess
import datetime
import rclpy
from rclpy.node import Node


TOPICS_TO_RECORD = [
    '/tumbller/imu/data',
    '/tumbller/odom',
    '/tumbller/scan',
    '/tumbller/battery_state',
    '/tumbller/balance_angle',
    '/tumbller/ir_obstacles',
    '/tumbller/robot_state',
    '/tumbller/cmd_vel',
    '/tumbller/raw_sensor_frame',
    '/map',
    '/tf',
    '/tf_static',
]


class BagRecordNode(Node):
    """ROS2 node for managing rosbag2 recording."""

    def __init__(self):
        super().__init__('bag_record')

        # Declare parameters
        self.declare_parameter('output_dir', '~/tumbller_bags')
        self.declare_parameter('bag_prefix', 'tumbller_run')

        # Get parameter values
        output_dir = os.path.expanduser(
            self.get_parameter('output_dir').value
        )
        bag_prefix = self.get_parameter('bag_prefix').value

        # Create output directory if it doesn't exist
        os.makedirs(output_dir, exist_ok=True)

        # Generate timestamped bag filename
        timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        bag_path = os.path.join(output_dir, f'{bag_prefix}_{timestamp}')

        # Construct rosbag2 record command
        cmd = [
            'ros2', 'bag', 'record',
            '--storage', 'mcap',
            '-o', bag_path,
        ] + TOPICS_TO_RECORD

        self.get_logger().info(f'Recording to: {bag_path}')
        self.get_logger().info(f'Topics being recorded: {len(TOPICS_TO_RECORD)}')

        # Start the rosbag2 recording subprocess
        try:
            self._proc = subprocess.Popen(cmd)
            self.get_logger().info('rosbag2 recording started successfully')
        except Exception as e:
            self.get_logger().error(f'Failed to start rosbag2 recording: {e}')
            self._proc = None

    def destroy_node(self):
        """Clean up by terminating the rosbag2 subprocess."""
        if self._proc and self._proc.poll() is None:
            self.get_logger().info('Terminating rosbag2 recording...')
            self._proc.terminate()
            try:
                self._proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.get_logger().warning('rosbag2 did not terminate, killing...')
                self._proc.kill()
                self._proc.wait()
        super().destroy_node()


def main(args=None):
    """Main entry point for the bag_record node."""
    rclpy.init(args=args)
    node = BagRecordNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Received interrupt signal')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
