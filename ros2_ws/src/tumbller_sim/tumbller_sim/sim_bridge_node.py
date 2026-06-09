"""ROS2 simulation bridge node for ELEGOO Tumbller V1.1.

Hardware-free drop-in replacement for ``serial_bridge_node``.  Simulates robot
physics using a unicycle kinematic model and publishes all the same topics at
the same rates and QoS settings as the real hardware node.  No serial port,
no numpy — pure Python 3 stdlib + rclpy.
"""
from __future__ import annotations

import math
import random
import threading
import time

import rclpy
import rclpy.node
import tf2_ros
from geometry_msgs.msg import (
    PoseStamped,
    Quaternion,
    TransformStamped,
    TwistStamped,
)
from nav_msgs.msg import Odometry, Path
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import BatteryState, Imu, JointState, LaserScan
from std_msgs.msg import Float32

from tumbller_msgs.msg import IrObstacles, RobotState, SensorFrame

# ---------------------------------------------------------------------------
# Motion / function mode constants (mirror of firmware modes.h)
# ---------------------------------------------------------------------------
MOTION_STANDBY   = 0
MOTION_FORWARD   = 1
MOTION_BACKWARD  = 2
MOTION_TURNLEFT  = 3
MOTION_TURNRIGHT = 4

FUNCTION_IDLE      = 0
FUNCTION_BLUETOOTH = 4

# cmd_vel thresholds (match serial_bridge_node)
SPEED_THRESHOLD = 0.05   # m/s
TURN_THRESHOLD  = 0.15   # rad/s

# Battery constants
BATTERY_VOLTAGE  = 8.4   # fully charged 2S LiPo
LOW_BATTERY_V    = 7.0

# Gravity
G = 9.80665

# MPU-6050 sensitivity constants
ACCEL_LSB_PER_G = 16384.0   # ±2 g range
GYRO_LSB_PER_DPS = 131.0    # ±250 °/s range

# ---------------------------------------------------------------------------
# QoS profiles (identical to serial_bridge_node)
# ---------------------------------------------------------------------------
_BEST_EFFORT_10 = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)
_RELIABLE_5 = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
)


# ---------------------------------------------------------------------------
# Helper
# ---------------------------------------------------------------------------

def _yaw_quaternion(theta: float) -> Quaternion:
    """Return a Quaternion representing a pure yaw rotation."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(theta / 2.0)
    q.w = math.cos(theta / 2.0)
    return q


def _yaw_pitch_quaternion(yaw: float, pitch: float) -> Quaternion:
    """Return a Quaternion for yaw (Z-axis) composed with pitch (Y-axis).

    Rotation order: pitch first, then yaw — matches a self-balancing robot
    that leans forward/back relative to its heading.
    """
    cy = math.cos(yaw / 2.0)
    sy = math.sin(yaw / 2.0)
    cp = math.cos(pitch / 2.0)
    sp = math.sin(pitch / 2.0)
    q = Quaternion()
    q.w =  cy * cp
    q.x = -sy * sp
    q.y =  cy * sp
    q.z =  sy * cp
    return q


_PATH_MAX_POSES = 500


def _clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


# ---------------------------------------------------------------------------
# Node
# ---------------------------------------------------------------------------

class SimBridgeNode(rclpy.node.Node):
    """Simulate the Tumbller hardware and publish ROS2 topics."""

    def __init__(self) -> None:
        super().__init__("sim_bridge")

        # ------------------------------------------------------------------
        # Declare parameters
        # ------------------------------------------------------------------
        self.declare_parameter("frame_id_imu",       "imu_link")
        self.declare_parameter("frame_id_base",      "base_link")
        self.declare_parameter("frame_id_scan",      "ultrasonic_link")
        self.declare_parameter("wheel_diameter_m",   0.065)
        self.declare_parameter("wheelbase_m",        0.112)
        self.declare_parameter("encoder_cpr",        20)
        self.declare_parameter("publish_rate_hz",    20.0)
        self.declare_parameter("imu_noise_sigma",    0.01)
        self.declare_parameter("obstacle_range_m",   0.0)
        self.declare_parameter("cmd_vel_timeout_s",  0.5)
        # EKF-01: suppress odom→base_link TF broadcast when EKF node owns the edge.
        # Default True preserves backwards compatibility for sim.launch.py and standalone use.
        self.declare_parameter("publish_tf", True)
        self._publish_tf_enabled: bool = self.get_parameter("publish_tf").value

        self._frame_id_imu  = self.get_parameter("frame_id_imu").value
        self._frame_id_base = self.get_parameter("frame_id_base").value
        self._frame_id_scan = self.get_parameter("frame_id_scan").value

        wheel_diameter = self.get_parameter("wheel_diameter_m").value
        self._wheelbase_m      = self.get_parameter("wheelbase_m").value
        encoder_cpr            = self.get_parameter("encoder_cpr").value
        self._meters_per_count = math.pi * wheel_diameter / encoder_cpr
        self._wheel_radius_m   = wheel_diameter / 2.0

        publish_rate_hz        = self.get_parameter("publish_rate_hz").value
        self._imu_noise_sigma  = self.get_parameter("imu_noise_sigma").value
        self._obstacle_range_m = self.get_parameter("obstacle_range_m").value
        self._cmd_vel_timeout  = self.get_parameter("cmd_vel_timeout_s").value

        # ------------------------------------------------------------------
        # Kinematic state
        # ------------------------------------------------------------------
        self._x     = 0.0
        self._y     = 0.0
        self._theta = 0.0

        # Accumulated encoder counts (integers, matching firmware)
        self._enc_left:  int = 0
        self._enc_right: int = 0

        # Wheel angles (radians) for JointState
        self._left_wheel_angle:  float = 0.0
        self._right_wheel_angle: float = 0.0

        # Odometry trail for Path topic
        self._path_poses: list = []

        # Previous vx for finite-difference acceleration (IMU ax)
        self._prev_vx = 0.0

        # ------------------------------------------------------------------
        # cmd_vel state (protected by lock — written from subscription
        # callback which may fire on a different thread)
        # ------------------------------------------------------------------
        self._cmd_lock            = threading.Lock()
        self._cmd_vx:  float      = 0.0
        self._cmd_wz:  float      = 0.0
        self._last_cmd_vel_time: float = time.monotonic()

        # ------------------------------------------------------------------
        # Timer bookkeeping
        # ------------------------------------------------------------------
        self._last_tick = self.get_clock().now()

        # ------------------------------------------------------------------
        # Publishers
        # ------------------------------------------------------------------
        self._pub_imu = self.create_publisher(
            Imu, "/tumbller/imu/data", _BEST_EFFORT_10)

        self._pub_odom = self.create_publisher(
            Odometry, "/tumbller/odom", _BEST_EFFORT_10)

        self._pub_scan = self.create_publisher(
            LaserScan, "/tumbller/scan", _BEST_EFFORT_10)

        self._pub_battery = self.create_publisher(
            BatteryState, "/tumbller/battery_state", _RELIABLE_5)

        self._pub_balance_angle = self.create_publisher(
            Float32, "/tumbller/balance_angle", _BEST_EFFORT_10)

        self._pub_ir = self.create_publisher(
            IrObstacles, "/tumbller/ir_obstacles", _BEST_EFFORT_10)

        self._pub_robot_state = self.create_publisher(
            RobotState, "/tumbller/robot_state", _RELIABLE_5)

        self._pub_raw = self.create_publisher(
            SensorFrame, "/tumbller/raw_sensor_frame", _BEST_EFFORT_10)

        self._pub_joint_states = self.create_publisher(
            JointState, "/joint_states", _RELIABLE_5)

        self._pub_path = self.create_publisher(
            Path, "/tumbller/path", _RELIABLE_5)

        # ------------------------------------------------------------------
        # TF broadcaster
        # ------------------------------------------------------------------
        self._tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # ------------------------------------------------------------------
        # Subscriptions
        # ------------------------------------------------------------------
        self.create_subscription(
            TwistStamped,
            "/tumbller/cmd_vel",
            self._cmd_vel_callback,
            _BEST_EFFORT_10,
        )

        # ------------------------------------------------------------------
        # Timer — drives all simulation and publishing
        # ------------------------------------------------------------------
        timer_period = 1.0 / publish_rate_hz
        self.create_timer(timer_period, self._tick)

        self.get_logger().info(
            f"SimBridgeNode started — rate={publish_rate_hz:.1f} Hz, "
            f"obstacle={self._obstacle_range_m:.2f} m"
        )

    # -----------------------------------------------------------------------
    # cmd_vel subscription callback
    # -----------------------------------------------------------------------

    def _cmd_vel_callback(self, msg: TwistStamped) -> None:
        """Store the latest velocity command (thread-safe)."""
        with self._cmd_lock:
            self._cmd_vx = msg.twist.linear.x
            self._cmd_wz = msg.twist.angular.z
            self._last_cmd_vel_time = time.monotonic()

    # -----------------------------------------------------------------------
    # Main simulation tick
    # -----------------------------------------------------------------------

    def _tick(self) -> None:
        """Advance physics and publish all topics."""
        # ------------------------------------------------------------------
        # Wall-clock dt (use actual elapsed time, not assumed 1/rate)
        # ------------------------------------------------------------------
        now_ros = self.get_clock().now()
        dt = (now_ros - self._last_tick).nanoseconds * 1e-9
        self._last_tick = now_ros

        # Guard against zero or negative dt at startup / clock jumps
        if dt <= 0.0 or dt > 1.0:
            dt = 1.0 / self.get_parameter("publish_rate_hz").value

        # ------------------------------------------------------------------
        # Read cmd_vel (timeout → zero)
        # ------------------------------------------------------------------
        with self._cmd_lock:
            age = time.monotonic() - self._last_cmd_vel_time
            if age > self._cmd_vel_timeout:
                vx = 0.0
                wz = 0.0
            else:
                vx = self._cmd_vx
                wz = self._cmd_wz

        # ------------------------------------------------------------------
        # Unicycle kinematics — integrate pose
        # ------------------------------------------------------------------
        v_left  = vx - wz * self._wheelbase_m / 2.0
        v_right = vx + wz * self._wheelbase_m / 2.0

        delta_s     = (v_right + v_left) / 2.0 * dt
        delta_theta = (v_right - v_left) / self._wheelbase_m * dt
        mid_theta   = self._theta + delta_theta / 2.0

        self._x     += delta_s * math.cos(mid_theta)
        self._y     += delta_s * math.sin(mid_theta)
        self._theta += delta_theta
        self._theta  = math.atan2(math.sin(self._theta), math.cos(self._theta))

        # Accumulate encoder counts (integers, matching firmware)
        self._enc_left  += round(v_left  * dt / self._meters_per_count)
        self._enc_right += round(v_right * dt / self._meters_per_count)

        # ------------------------------------------------------------------
        # Derived quantities
        # ------------------------------------------------------------------
        # Finite-difference acceleration for IMU ax
        vx_dot = (vx - self._prev_vx) / dt
        self._prev_vx = vx

        # Balance angle (degrees): forward lean proportional to speed
        balance_angle = _clamp(
            -vx * 5.0 + random.gauss(0.0, 0.3),
            -10.0, 10.0,
        )

        # Motion / function mode
        motion_mode, function_mode = _classify_motion(vx, wz)

        # ------------------------------------------------------------------
        # Common header stamp
        # ------------------------------------------------------------------
        now = now_ros.to_msg()

        # ------------------------------------------------------------------
        # Publish all topics
        # ------------------------------------------------------------------
        self._publish_imu(now, vx_dot, wz, balance_angle)
        self._publish_odom(now, vx, wz)
        self._publish_tf(now, balance_angle)
        self._publish_scan(now)
        self._publish_battery(now)
        self._publish_balance_angle(balance_angle)
        self._publish_ir(now)
        self._publish_robot_state(now, balance_angle, motion_mode, function_mode)
        self._publish_raw_frame(now, vx, wz, balance_angle, motion_mode, function_mode)
        self._publish_joint_states(now, v_left, v_right, dt)
        self._publish_path(now)

    # -----------------------------------------------------------------------
    # Per-topic publish helpers
    # -----------------------------------------------------------------------

    def _publish_imu(
        self,
        now,
        vx_dot: float,
        wz: float,
        balance_angle: float,
    ) -> None:
        """Publish sensor_msgs/Imu."""
        s = self._imu_noise_sigma
        imu = Imu()
        imu.header.stamp    = now
        imu.header.frame_id = self._frame_id_imu

        # Orientation: yaw from current theta (matching real odom)
        imu.orientation = _yaw_quaternion(self._theta)
        imu.orientation_covariance = [
            0.01, 0.0,  0.0,
            0.0,  9999, 0.0,
            0.0,  0.0,  9999,
        ]

        # Angular velocity
        imu.angular_velocity.x = random.gauss(0.0, 0.002)
        imu.angular_velocity.y = random.gauss(0.0, 0.002)
        imu.angular_velocity.z = wz + random.gauss(0.0, 0.005)
        imu.angular_velocity_covariance = [
            0.001, 0.0,   0.0,
            0.0,   0.001, 0.0,
            0.0,   0.0,   0.001,
        ]

        # Linear acceleration: tilt-derived ax, gravity in z
        imu.linear_acceleration.x = -vx_dot * 1.0 + random.gauss(0.0, s)
        imu.linear_acceleration.y = random.gauss(0.0, 0.02)
        imu.linear_acceleration.z = G + random.gauss(0.0, 0.02)
        imu.linear_acceleration_covariance = [
            0.04, 0.0,  0.0,
            0.0,  0.04, 0.0,
            0.0,  0.0,  0.04,
        ]

        self._pub_imu.publish(imu)

    def _publish_odom(self, now, vx: float, wz: float) -> None:
        """Publish nav_msgs/Odometry."""
        odom = Odometry()
        odom.header.stamp    = now
        odom.header.frame_id = "odom"
        odom.child_frame_id  = self._frame_id_base

        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = _yaw_quaternion(self._theta)
        odom.pose.covariance = [
            0.001, 0.0,   0.0,   0.0,   0.0,   0.0,
            0.0,   0.001, 0.0,   0.0,   0.0,   0.0,
            0.0,   0.0,   1e-9,  0.0,   0.0,   0.0,
            0.0,   0.0,   0.0,   1e-9,  0.0,   0.0,
            0.0,   0.0,   0.0,   0.0,   1e-9,  0.0,
            0.0,   0.0,   0.0,   0.0,   0.0,   0.005,
        ]

        # Twist: actual commanded velocities
        v_left  = vx - wz * self._wheelbase_m / 2.0
        v_right = vx + wz * self._wheelbase_m / 2.0
        odom.twist.twist.linear.x  = (v_left + v_right) / 2.0
        odom.twist.twist.angular.z = wz
        odom.twist.covariance = [
            0.001, 0.0,   0.0,   0.0,   0.0,   0.0,
            0.0,   0.001, 0.0,   0.0,   0.0,   0.0,
            0.0,   0.0,   1e-9,  0.0,   0.0,   0.0,
            0.0,   0.0,   0.0,   1e-9,  0.0,   0.0,
            0.0,   0.0,   0.0,   0.0,   1e-9,  0.0,
            0.0,   0.0,   0.0,   0.0,   0.0,   0.005,
        ]

        self._pub_odom.publish(odom)

    def _publish_tf(self, now, balance_angle: float) -> None:
        """Broadcast odom → base_link transform with yaw and body-tilt pitch."""
        pitch_rad = balance_angle * math.pi / 180.0
        tf_msg = TransformStamped()
        tf_msg.header.stamp    = now
        tf_msg.header.frame_id = "odom"
        tf_msg.child_frame_id  = self._frame_id_base
        tf_msg.transform.translation.x = self._x
        tf_msg.transform.translation.y = self._y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation = _yaw_pitch_quaternion(self._theta, pitch_rad)
        if self._publish_tf_enabled:
            self._tf_broadcaster.sendTransform(tf_msg)

    def _publish_joint_states(
        self, now, v_left: float, v_right: float, dt: float
    ) -> None:
        """Publish sensor_msgs/JointState so wheels visually rotate in Foxglove."""
        self._left_wheel_angle  += v_left  * dt / self._wheel_radius_m
        self._right_wheel_angle += v_right * dt / self._wheel_radius_m

        js = JointState()
        js.header.stamp = now
        js.name     = ["left_wheel_joint", "right_wheel_joint"]
        js.position = [self._left_wheel_angle, self._right_wheel_angle]
        js.velocity = [
            v_left  / self._wheel_radius_m,
            v_right / self._wheel_radius_m,
        ]
        js.effort = []
        self._pub_joint_states.publish(js)

    def _publish_path(self, now) -> None:
        """Append current pose to nav_msgs/Path so Foxglove draws an odometry trail."""
        ps = PoseStamped()
        ps.header.stamp    = now
        ps.header.frame_id = "odom"
        ps.pose.position.x = self._x
        ps.pose.position.y = self._y
        ps.pose.position.z = 0.0
        ps.pose.orientation = _yaw_quaternion(self._theta)
        self._path_poses.append(ps)
        if len(self._path_poses) > _PATH_MAX_POSES:
            self._path_poses = self._path_poses[-_PATH_MAX_POSES:]

        path = Path()
        path.header.stamp    = now
        path.header.frame_id = "odom"
        path.poses = self._path_poses
        self._pub_path.publish(path)

    def _publish_scan(self, now) -> None:
        """Publish sensor_msgs/LaserScan (single-beam ultrasonic)."""
        scan = LaserScan()
        scan.header.stamp    = now
        scan.header.frame_id = self._frame_id_scan
        scan.angle_min       = 0.0
        scan.angle_max       = 0.0
        scan.angle_increment = 0.0
        scan.time_increment  = 0.0
        scan.scan_time       = 0.05
        scan.range_min       = 0.02
        scan.range_max       = 4.00

        obs = self._obstacle_range_m
        if obs > 0.0 and obs < 4.0:
            range_m = obs + random.gauss(0.0, 0.02)
            scan.ranges = [range_m]
        else:
            scan.ranges = [float("inf")]
        scan.intensities = []

        self._pub_scan.publish(scan)

    def _publish_battery(self, now) -> None:
        """Publish sensor_msgs/BatteryState."""
        battery = BatteryState()
        battery.header.stamp    = now
        battery.header.frame_id = ""
        battery.voltage         = BATTERY_VOLTAGE
        battery.present         = True
        battery.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        battery.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        self._pub_battery.publish(battery)

    def _publish_balance_angle(self, balance_angle: float) -> None:
        """Publish std_msgs/Float32 balance angle in degrees."""
        msg = Float32()
        msg.data = balance_angle
        self._pub_balance_angle.publish(msg)

    def _publish_ir(self, now) -> None:
        """Publish tumbller_msgs/IrObstacles."""
        obs = self._obstacle_range_m
        ir = IrObstacles()
        ir.header.stamp    = now
        ir.header.frame_id = self._frame_id_base
        # Left IR detects close obstacles (<15 cm); right is clear
        ir.left_obstacle  = (obs > 0.0 and obs < 0.15)
        ir.right_obstacle = False
        self._pub_ir.publish(ir)

    def _publish_robot_state(
        self,
        now,
        balance_angle: float,
        motion_mode: int,
        function_mode: int,
    ) -> None:
        """Publish tumbller_msgs/RobotState."""
        rs = RobotState()
        rs.header.stamp    = now
        rs.header.frame_id = self._frame_id_base
        rs.motion_mode     = motion_mode
        rs.function_mode   = function_mode
        rs.kalman_angle    = balance_angle
        rs.battery_voltage = BATTERY_VOLTAGE
        rs.low_battery     = False
        self._pub_robot_state.publish(rs)

    def _publish_raw_frame(
        self,
        now,
        vx: float,
        wz: float,
        balance_angle: float,
        motion_mode: int,
        function_mode: int,
    ) -> None:
        """Publish tumbller_msgs/SensorFrame with simulated raw LSB values."""
        raw = SensorFrame()
        raw.header.stamp    = now
        raw.header.frame_id = self._frame_id_base

        # firmware_timestamp_ms: monotonic milliseconds, wrapping at 2^32
        raw.firmware_timestamp_ms = int(time.monotonic() * 1000) % (2 ** 32)

        # Simulate MPU-6050 raw accelerometer values (LSB, ±2g = 16384 LSB/g)
        # Robot upright: az ≈ +1g, tilt-derived ax from speed
        angle_rad = balance_angle * math.pi / 180.0
        ax_accel  = int(-vx * 5.0 * math.pi / 180.0 * ACCEL_LSB_PER_G / G)
        raw.ax = _clamp_int16(ax_accel + int(random.gauss(0.0, 50)))
        raw.ay = _clamp_int16(int(random.gauss(0.0, 30)))
        raw.az = _clamp_int16(int(G / G * ACCEL_LSB_PER_G) + int(random.gauss(0.0, 50)))

        # Gyroscope raw values (LSB, ±250°/s = 131 LSB/°/s)
        raw.gx = _clamp_int16(int(random.gauss(0.0, 10)))
        raw.gy = _clamp_int16(int(random.gauss(0.0, 5)))
        raw.gz = _clamp_int16(int(-wz * 180.0 / math.pi * GYRO_LSB_PER_DPS) + int(random.gauss(0.0, 5)))

        raw.kalman_angle = balance_angle

        raw.encoder_left_cumulative  = self._enc_left
        raw.encoder_right_cumulative = self._enc_right

        obs = self._obstacle_range_m
        raw.ultrasonic_cm = (obs * 100.0) if (obs > 0.0 and obs < 4.0) else 0.0

        raw.battery_voltage = BATTERY_VOLTAGE
        raw.motion_mode     = motion_mode
        raw.function_mode   = function_mode

        # IR matches the IrObstacles publisher
        raw.left_ir_obstacle  = (obs > 0.0 and obs < 0.15)
        raw.right_ir_obstacle = False

        self._pub_raw.publish(raw)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _classify_motion(vx: float, wz: float) -> tuple[int, int]:
    """Return (motion_mode, function_mode) from instantaneous velocity."""
    if abs(vx) >= SPEED_THRESHOLD:
        motion = MOTION_FORWARD if vx > 0.0 else MOTION_BACKWARD
        func   = FUNCTION_BLUETOOTH
    elif abs(wz) >= TURN_THRESHOLD:
        motion = MOTION_TURNLEFT if wz > 0.0 else MOTION_TURNRIGHT
        func   = FUNCTION_BLUETOOTH
    else:
        motion = MOTION_STANDBY
        func   = FUNCTION_IDLE
    return motion, func


def _clamp_int16(value: int) -> int:
    """Clamp to signed 16-bit integer range."""
    return max(-32768, min(32767, value))


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main(args=None):
    rclpy.init(args=args)
    node = SimBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
