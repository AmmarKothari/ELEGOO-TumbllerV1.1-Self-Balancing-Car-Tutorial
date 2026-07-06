"""ROS2 serial bridge node for ELEGOO Tumbller V1.1.

Reads COBS-framed binary messages from the Arduino firmware over UART and
publishes them as standard ROS2 messages.  Also forwards cmd_vel commands
back to the firmware as CMD_MOTION frames.
"""

from __future__ import annotations

import math
import struct
import threading
from typing import Optional

import rclpy
import rclpy.node
import serial
from rclpy.time import Time
import tf2_ros
from geometry_msgs.msg import (
    Quaternion,
    TransformStamped,
    TwistStamped,
)
from nav_msgs.msg import Odometry
from rclpy.qos import (
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import BatteryState, Imu, LaserScan
from std_msgs.msg import Empty, Float32

from tumbller_hardware_interface.protocol import (
    MSG_DEBUG,
    MSG_HEARTBEAT,
    MSG_SENSOR_DATA,
    decode_sensor_data,
    encode_cmd_reset_odom,
    encode_cmd_velocity,
    parse_frame,
)

# ---------------------------------------------------------------------------
# Custom message types (generated from tumbller_msgs)
# ---------------------------------------------------------------------------
from tumbller_msgs.msg import IrObstacles, RobotState, SensorFrame

# ---------------------------------------------------------------------------
# Motion / function mode constants (mirror of firmware modes.h)
# ---------------------------------------------------------------------------
MOTION_STANDBY = 0
MOTION_FORWARD = 1
MOTION_BACKWARD = 2
MOTION_TURNLEFT = 3
MOTION_TURNRIGHT = 4

FUNCTION_IDLE = 0
FUNCTION_BLUETOOTH = 4

# ---------------------------------------------------------------------------
# Physical constants (defaults; overridden by ROS params)
# ---------------------------------------------------------------------------
_DEFAULT_WHEEL_DIAMETER_M = 0.065
_DEFAULT_WHEELBASE_M = 0.112
_DEFAULT_ENCODER_CPR = 20

# cmd_vel thresholds
SPEED_THRESHOLD = 0.05  # m/s
TURN_THRESHOLD = 0.15  # rad/s

# Battery low-voltage threshold (firmware uses 7.0 V)
LOW_BATTERY_V = 7.0

# ---------------------------------------------------------------------------
# QoS helpers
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

# Gravity constant
G = 9.80665


class SerialBridgeNode(rclpy.node.Node):
    """Bridge between Tumbller firmware UART and ROS2 topics."""

    def __init__(self) -> None:
        super().__init__("serial_bridge")

        # ------------------------------------------------------------------
        # Declare parameters
        # ------------------------------------------------------------------
        self.declare_parameter("port", "/dev/ttyUSB0")
        self.declare_parameter("baud_rate", 115200)
        self.declare_parameter("frame_id_imu", "imu_link")
        self.declare_parameter("frame_id_base", "base_link")
        self.declare_parameter("frame_id_scan", "ultrasonic_link")
        self.declare_parameter("wheel_diameter_m", _DEFAULT_WHEEL_DIAMETER_M)
        self.declare_parameter("wheelbase_m", _DEFAULT_WHEELBASE_M)
        self.declare_parameter("encoder_cpr", _DEFAULT_ENCODER_CPR)
        # EKF-01: allow launch files to suppress the bridge TF broadcast when
        # robot_localization EKF owns the odom→base_link edge.
        # Default True preserves backwards compatibility for tumbller.launch.py and slam.launch.py.
        self.declare_parameter("publish_tf", True)
        self._publish_tf_enabled: bool = self.get_parameter("publish_tf").value

        port = self.get_parameter("port").value
        baud_rate = self.get_parameter("baud_rate").value
        self._frame_id_imu = self.get_parameter("frame_id_imu").value
        self._frame_id_base = self.get_parameter("frame_id_base").value
        self._frame_id_scan = self.get_parameter("frame_id_scan").value

        wheel_diameter = self.get_parameter("wheel_diameter_m").value
        wheelbase = self.get_parameter("wheelbase_m").value
        encoder_cpr = self.get_parameter("encoder_cpr").value

        self._wheelbase_m = wheelbase
        self._meters_per_count = (math.pi * wheel_diameter) / encoder_cpr

        # ------------------------------------------------------------------
        # Odometry state
        # ------------------------------------------------------------------
        self._x = 0.0
        self._y = 0.0
        self._theta = 0.0

        # Encoder initialisation guard: on the very first sensor frame we seed
        # the previous encoder values from the incoming counts so that we do
        # NOT produce a phantom delta at startup (the firmware counters may be
        # non-zero when the node connects or reconnects).
        self._enc_left_prev: Optional[int] = None
        self._enc_right_prev: Optional[int] = None

        # Firmware timestamp epoch rebase (ROS2-04)
        self._first_timestamp_ms: Optional[int] = None
        self._epoch_base_ns: int = 0

        # Previous firmware timestamp for odom twist dt computation (ROS2-02)
        self._prev_timestamp_ms: Optional[int] = None

        # ------------------------------------------------------------------
        # Serial port
        # ------------------------------------------------------------------
        self._serial = serial.Serial(port, baud_rate, timeout=0.01)
        self._serial_lock = threading.Lock()

        # ------------------------------------------------------------------
        # RX buffer (accumulates bytes between 0x00 delimiters)
        # ------------------------------------------------------------------
        self._rx_buf: bytearray = bytearray()

        # ------------------------------------------------------------------
        # Publishers
        # ------------------------------------------------------------------
        self._pub_imu = self.create_publisher(
            Imu, "/tumbller/imu/data", _BEST_EFFORT_10
        )

        self._pub_odom = self.create_publisher(
            Odometry, "/tumbller/odom", _BEST_EFFORT_10
        )

        self._pub_scan = self.create_publisher(
            LaserScan, "/tumbller/scan", _BEST_EFFORT_10
        )

        self._pub_battery = self.create_publisher(
            BatteryState, "/tumbller/battery_state", _RELIABLE_5
        )

        self._pub_balance_angle = self.create_publisher(
            Float32, "/tumbller/balance_angle", _BEST_EFFORT_10
        )

        self._pub_ir = self.create_publisher(
            IrObstacles, "/tumbller/ir_obstacles", _BEST_EFFORT_10
        )

        self._pub_robot_state = self.create_publisher(
            RobotState, "/tumbller/robot_state", _RELIABLE_5
        )

        self._pub_raw = self.create_publisher(
            SensorFrame, "/tumbller/raw_sensor_frame", _BEST_EFFORT_10
        )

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

        self.create_subscription(
            Empty,
            "/tumbller/cmd_reset_odom",
            self._cmd_reset_odom_callback,
            _RELIABLE_5,
        )

        # ------------------------------------------------------------------
        # Serial reader thread
        # ------------------------------------------------------------------
        self._reader_thread = threading.Thread(target=self._serial_reader, daemon=True)
        self._reader_thread.start()

        self.get_logger().info(f"SerialBridgeNode started on {port} @ {baud_rate} baud")

    # -----------------------------------------------------------------------
    # Serial reading thread
    # -----------------------------------------------------------------------

    def _serial_reader(self) -> None:
        """Background thread: read bytes from serial and process each one."""
        while True:
            try:
                data = self._serial.read(64)
            except serial.SerialException as exc:
                self.get_logger().error(f"Serial read error: {exc}")
                break

            for b in data:
                self._process_byte(b)

    # -----------------------------------------------------------------------
    # Byte-level framing
    # -----------------------------------------------------------------------

    def _process_byte(self, b: int) -> None:
        """Accumulate bytes; dispatch a complete COBS frame on 0x00."""
        if b != 0x00:
            self._rx_buf.append(b)
        else:
            if self._rx_buf:
                self._process_frame(bytes(self._rx_buf))
            self._rx_buf.clear()

    def _process_frame(self, raw_cobs: bytes) -> None:
        """Decode a COBS frame and dispatch to the appropriate handler."""
        # parse_frame handles COBS decode internally — do not pre-decode here.
        result = parse_frame(raw_cobs)
        if result is None:
            self.get_logger().debug("Frame parse / checksum failed")
            return

        msg_type, payload = result

        if msg_type == MSG_SENSOR_DATA:
            self._handle_sensor_data(payload)
        elif msg_type == MSG_HEARTBEAT:
            self._handle_heartbeat(payload)
        elif msg_type == MSG_DEBUG:
            self._handle_debug(payload)
        else:
            self.get_logger().debug(f"Unknown msg_type=0x{msg_type:02X}")

    # -----------------------------------------------------------------------
    # Sensor data handler
    # -----------------------------------------------------------------------

    def _handle_sensor_data(self, payload: bytes) -> None:
        """Decode sensor data and publish all topics."""
        try:
            sd = decode_sensor_data(payload)
        except (ValueError, struct.error) as exc:
            self.get_logger().error(f"Sensor decode error: {exc}")
            return

        # Firmware timestamp → wall-clock stamp (ROS2-04)
        # sd.timestamp_ms is uint32 ms-since-boot, not epoch.
        # We capture the ROS wall time at the first frame and add the firmware delta.
        # Using self.get_clock().now() (not time.time()) preserves sim-time compatibility.
        if self._first_timestamp_ms is None:
            self._first_timestamp_ms = sd.timestamp_ms
            self._epoch_base_ns = self.get_clock().now().nanoseconds
        delta_ns = (
            (sd.timestamp_ms - self._first_timestamp_ms) % (1 << 32)
        ) * 1_000_000
        stamp_ns = self._epoch_base_ns + delta_ns
        _stamp_msg = Time(nanoseconds=stamp_ns).to_msg()

        # ------------------------------------------------------------------
        # Odometry — guard against phantom delta on first frame
        # ------------------------------------------------------------------
        if self._enc_left_prev is None:
            # Seed from incoming counts; skip odometry update this frame
            self._enc_left_prev = sd.encoder_left_cumulative
            self._enc_right_prev = sd.encoder_right_cumulative
            _delta_s = 0.0
            _delta_theta = 0.0
        else:
            (self._x, self._y, self._theta, _delta_s, _delta_theta) = (
                self._compute_odometry(
                    sd.encoder_left_cumulative,
                    sd.encoder_right_cumulative,
                )
            )
            self._enc_left_prev = sd.encoder_left_cumulative
            self._enc_right_prev = sd.encoder_right_cumulative

        # Odom twist velocity (ROS2-02) — requires dt from firmware timestamps
        if self._prev_timestamp_ms is not None:
            _dt = ((sd.timestamp_ms - self._prev_timestamp_ms) % (1 << 32)) / 1000.0
            if _dt > 0.0:
                _odom_vx = _delta_s / _dt
                _odom_wz = _delta_theta / _dt
            else:
                _odom_vx = 0.0
                _odom_wz = 0.0
        else:
            _odom_vx = 0.0
            _odom_wz = 0.0
        self._prev_timestamp_ms = sd.timestamp_ms

        # ------------------------------------------------------------------
        # IMU
        # ------------------------------------------------------------------
        angle_rad = sd.kalman_angle * math.pi / 180.0
        imu = Imu()
        imu.header.stamp = _stamp_msg
        imu.header.frame_id = self._frame_id_imu

        # Tilt is encoded as a rotation about the X axis.
        # Per REP-103, X-rotation is roll; however, the MPU6050 mounting determines
        # whether kalman_angle is physically roll or pitch.  Verify axis on hardware
        # (Phase 5) — do not rely on this orientation for EKF until confirmed.
        imu.orientation.x = math.sin(angle_rad / 2.0)
        imu.orientation.y = 0.0
        imu.orientation.z = 0.0
        imu.orientation.w = math.cos(angle_rad / 2.0)
        imu.orientation_covariance = [
            0.01,
            0.0,
            0.0,
            0.0,
            9999,
            0.0,
            0.0,
            0.0,
            9999,
        ]

        imu.angular_velocity.x = (sd.gx / 131.0) * math.pi / 180.0
        imu.angular_velocity.y = (sd.gy / 131.0) * math.pi / 180.0
        imu.angular_velocity.z = (sd.gz / 131.0) * math.pi / 180.0
        imu.angular_velocity_covariance = [
            0.001,
            0.0,
            0.0,
            0.0,
            0.001,
            0.0,
            0.0,
            0.0,
            0.001,
        ]

        imu.linear_acceleration.x = (sd.ax / 16384.0) * G
        imu.linear_acceleration.y = (sd.ay / 16384.0) * G
        imu.linear_acceleration.z = (sd.az / 16384.0) * G
        imu.linear_acceleration_covariance = [
            0.04,
            0.0,
            0.0,
            0.0,
            0.04,
            0.0,
            0.0,
            0.0,
            0.04,
        ]

        self._pub_imu.publish(imu)

        # ------------------------------------------------------------------
        # Odometry + TF
        # ------------------------------------------------------------------
        odom = Odometry()
        odom.header.stamp = _stamp_msg
        odom.header.frame_id = "odom"
        odom.child_frame_id = self._frame_id_base

        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.position.z = 0.0

        # Yaw quaternion: q = (0, 0, sin(theta/2), cos(theta/2))
        odom.pose.pose.orientation = _yaw_quaternion(self._theta)

        # Slip-honest covariances for 20-CPR encoders on a self-balancing robot (ROS2-02).
        # x/y: 0.1 m^2 (±0.32 m 1-sigma), yaw: 0.2 rad^2 (±0.45 rad 1-sigma).
        # z/roll/pitch constrained (robot stays on floor) — 1e-6 keeps EKF numerically stable.
        # Twist covariance non-zero: vx 0.1 m^2/s^2, wz 0.1 rad^2/s^2.
        odom.pose.covariance = [
            0.1,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.1,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1e-6,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1e-6,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1e-6,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.2,
        ]
        odom.twist.twist.linear.x = _odom_vx
        odom.twist.twist.angular.z = _odom_wz
        odom.twist.covariance = [
            0.1,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1e-6,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1e-6,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1e-6,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            1e-6,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.1,
        ]
        self._pub_odom.publish(odom)

        # TF: odom → base_link
        tf_msg = TransformStamped()
        tf_msg.header.stamp = _stamp_msg
        tf_msg.header.frame_id = "odom"
        tf_msg.child_frame_id = self._frame_id_base
        tf_msg.transform.translation.x = self._x
        tf_msg.transform.translation.y = self._y
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation = _yaw_quaternion(self._theta)
        if self._publish_tf_enabled:
            self._tf_broadcaster.sendTransform(tf_msg)

        # ------------------------------------------------------------------
        # LaserScan (single-point from ultrasonic)
        # ------------------------------------------------------------------
        scan = LaserScan()
        scan.header.stamp = _stamp_msg
        scan.header.frame_id = self._frame_id_scan
        scan.angle_min = 0.0
        scan.angle_max = 0.0
        scan.angle_increment = 0.0
        scan.time_increment = 0.0
        scan.scan_time = 0.05
        scan.range_min = 0.02
        scan.range_max = 4.00

        range_m = sd.ultrasonic_cm / 100.0
        in_range = 2.0 <= sd.ultrasonic_cm <= 400.0
        scan.ranges = [range_m if in_range else float("inf")]
        scan.intensities = []

        self._pub_scan.publish(scan)

        # ------------------------------------------------------------------
        # Battery state
        # ------------------------------------------------------------------
        battery = BatteryState()
        battery.header.stamp = _stamp_msg
        battery.header.frame_id = ""
        battery.voltage = sd.battery_voltage
        battery.present = True
        # Leave unset fields at defaults (NaN / 0)
        self._pub_battery.publish(battery)

        # ------------------------------------------------------------------
        # Balance angle
        # ------------------------------------------------------------------
        balance = Float32()
        balance.data = sd.kalman_angle
        self._pub_balance_angle.publish(balance)

        # ------------------------------------------------------------------
        # IR obstacles
        # ------------------------------------------------------------------
        ir = IrObstacles()
        ir.header.stamp = _stamp_msg
        ir.header.frame_id = self._frame_id_base
        ir.left_obstacle = sd.left_ir_obstacle
        ir.right_obstacle = sd.right_ir_obstacle
        self._pub_ir.publish(ir)

        # ------------------------------------------------------------------
        # Robot state
        # ------------------------------------------------------------------
        robot_state = RobotState()
        robot_state.header.stamp = _stamp_msg
        robot_state.header.frame_id = self._frame_id_base
        robot_state.motion_mode = sd.motion_mode
        robot_state.function_mode = sd.function_mode
        robot_state.kalman_angle = sd.kalman_angle
        robot_state.battery_voltage = sd.battery_voltage
        robot_state.low_battery = sd.battery_voltage < LOW_BATTERY_V
        self._pub_robot_state.publish(robot_state)

        # ------------------------------------------------------------------
        # Raw sensor frame (pass-through)
        # ------------------------------------------------------------------
        raw_frame = SensorFrame()
        raw_frame.header.stamp = _stamp_msg
        raw_frame.header.frame_id = self._frame_id_base
        raw_frame.firmware_timestamp_ms = sd.timestamp_ms
        raw_frame.ax = sd.ax
        raw_frame.ay = sd.ay
        raw_frame.az = sd.az
        raw_frame.gx = sd.gx
        raw_frame.gy = sd.gy
        raw_frame.gz = sd.gz
        raw_frame.kalman_angle = sd.kalman_angle
        raw_frame.encoder_left_cumulative = sd.encoder_left_cumulative
        raw_frame.encoder_right_cumulative = sd.encoder_right_cumulative
        raw_frame.ultrasonic_cm = sd.ultrasonic_cm
        raw_frame.battery_voltage = sd.battery_voltage
        raw_frame.motion_mode = sd.motion_mode
        raw_frame.function_mode = sd.function_mode
        raw_frame.left_ir_obstacle = sd.left_ir_obstacle
        raw_frame.right_ir_obstacle = sd.right_ir_obstacle
        self._pub_raw.publish(raw_frame)

    # -----------------------------------------------------------------------
    # Heartbeat handler
    # -----------------------------------------------------------------------

    def _handle_heartbeat(self, payload: bytes) -> None:
        """Log the firmware uptime from a HEARTBEAT message."""
        if len(payload) >= 4:
            (uptime_ms,) = struct.unpack("<I", payload[:4])
            self.get_logger().debug(f"Heartbeat: uptime={uptime_ms} ms")
        else:
            self.get_logger().debug("Heartbeat received (short payload)")

    # -----------------------------------------------------------------------
    # Debug message handler
    # -----------------------------------------------------------------------

    def _handle_debug(self, payload: bytes) -> None:
        """Log a firmware debug string delivered via MSG_DEBUG frame."""
        try:
            msg = payload.decode("utf-8", errors="replace")
        except Exception:
            msg = payload.hex()
        self.get_logger().debug(f"[firmware] {msg}")

    # -----------------------------------------------------------------------
    # Odometry computation
    # -----------------------------------------------------------------------

    def _compute_odometry(
        self,
        enc_left_new: int,
        enc_right_new: int,
    ) -> tuple[float, float, float, float, float]:
        """Update dead-reckoning (x, y, theta) from new cumulative encoder counts.

        Uses midpoint integration:
          delta_s     = mean wheel arc length
          delta_theta = differential arc / wheelbase
          x, y updated along direction mid_theta = theta + delta_theta/2
        Returns updated (x, y, theta, delta_s, delta_theta) without mutating instance state.
        """
        # Caller guarantees prevs are seeded before calling (seeding guard in _handle_sensor_data).
        # If a concurrent reset races between the seeding-guard check and this call,
        # treat it as an un-seeded frame and return zero deltas safely.
        if self._enc_left_prev is None or self._enc_right_prev is None:
            return self._x, self._y, self._theta, 0.0, 0.0
        delta_left = (enc_left_new - self._enc_left_prev) * self._meters_per_count
        delta_right = (enc_right_new - self._enc_right_prev) * self._meters_per_count
        delta_s = (delta_right + delta_left) / 2.0
        delta_theta = (delta_right - delta_left) / self._wheelbase_m

        mid_theta = self._theta + delta_theta / 2.0
        x = self._x + delta_s * math.cos(mid_theta)
        y = self._y + delta_s * math.sin(mid_theta)
        theta = self._theta + delta_theta
        theta = math.atan2(math.sin(theta), math.cos(theta))  # wrap to (-π, π]

        return x, y, theta, delta_s, delta_theta

    # -----------------------------------------------------------------------
    # cmd_vel subscription callback
    # -----------------------------------------------------------------------

    def _cmd_vel_callback(self, msg: TwistStamped) -> None:
        """Convert TwistStamped to CMD_VELOCITY (0x05) and send over serial (PROTO-02)."""
        linear_x = msg.twist.linear.x
        angular_z = msg.twist.angular.z
        # Clamp to int16 wire range before packing — silent clamp
        linear_mm_s = max(-32768, min(32767, int(linear_x * 1000)))
        angular_mrad_s = max(-32768, min(32767, int(angular_z * 1000)))
        wire = encode_cmd_velocity(linear_mm_s, angular_mrad_s)
        with self._serial_lock:
            self._serial.write(wire)

    def _cmd_reset_odom_callback(self, msg: Empty) -> None:
        """Send CMD_RESET_ODOM to firmware and reset local odometry state (PROTO-03).

        Resetting local state ensures the next SENSOR_DATA frame re-seeds encoder
        prevs via the existing seeding guard, preventing phantom odometry deltas.
        Also resets timestamp epoch so the next frame re-bases the clock origin.
        """
        wire = encode_cmd_reset_odom()
        with self._serial_lock:
            self._serial.write(wire)
        # Reset local odometry and timestamp state
        self._x = 0.0
        self._y = 0.0
        self._theta = 0.0
        self._enc_left_prev = None
        self._enc_right_prev = None
        self._prev_timestamp_ms = None
        self._first_timestamp_ms = None
        # _epoch_base_ns will be re-seeded on the next SENSOR_DATA frame

    # -----------------------------------------------------------------------
    # Cleanup
    # -----------------------------------------------------------------------

    def destroy_node(self) -> None:
        if self._serial.is_open:
            self._serial.close()
        super().destroy_node()


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------


def _yaw_quaternion(theta: float) -> Quaternion:
    """Return a Quaternion representing a pure yaw rotation."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(theta / 2.0)
    q.w = math.cos(theta / 2.0)
    return q


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
