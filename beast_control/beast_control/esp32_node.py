#!/usr/bin/env python3
"""
esp32_node - interface to the Beast's ESP32 control board over a serial port.

The board takes one JSON command per line (drive, pan-tilt, LEDs) and streams T=1001 feedback
frames with the IMU, the wheel encoders and the battery voltage.

Subscribes:
    cmd_vel          geometry_msgs/TwistStamped      Track velocity (linear.x, angular.z)
    emergency_stop   std_srvs/SetBool (service)      true stops the tracks and ignores cmd_vel until false
    pan_tilt/command sensor_msgs/JointState          Pan and tilt positions in rad, by joint name
    led_ctrl         std_msgs/Float32MultiArray      [IO4, IO5] LED levels

Publishes:
    imu/data_raw     sensor_msgs/Imu                 Accelerometer and gyro
    imu/mag          sensor_msgs/MagneticField       Magnetometer
    battery_state    sensor_msgs/BatteryState        Voltage only
    diagnostics      diagnostic_msgs/DiagnosticArray Port and feedback state, battery level
    odom             nav_msgs/Odometry               Wheel odometry (and odom -> base TF)

Parameters:
    port, baudrate           Serial device (pyserial URLs such as loop:// work too) and its speed
    imu_frame                Frame of the IMU messages
    odom_frame, base_frame   Frames of odom and its TF
    publish_odom_tf          Broadcast odom -> base_frame
    track_width              Distance between the tracks in m, for the heading from the encoders
    cmd_timeout              Stop the tracks after this many seconds without cmd_vel
    min_angular_velocity     Smallest rad/s sent when turning in place (0.0 disables)
    pan_joint, tilt_joint    Names looked up in pan_tilt/command
    battery_warn_voltage     Battery diagnostics turn to WARN below this voltage
    battery_error_voltage    ... and to ERROR below this one (Waveshare warns under 9 V)
    pan_tilt_speed           Servo speed sent with every pan-tilt command
    pan_limit_deg            Pan is clamped to +-this
    tilt_min_deg, tilt_max_deg   Tilt is clamped to this range
"""

import json
import math
import threading
import time

import rclpy
import serial
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy._rclpy_pybind11.service_introspection import ServiceIntrospectionState
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, LivelinessPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, Imu, JointState, MagneticField
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster

FEEDBACK = 1001
CMD_VEL = 13
CMD_PAN_TILT = 134
CMD_LED = 132

GRAVITY = 9.8
ACCEL_LSB_PER_G = 8192.0
GYRO_LSB_PER_DPS = 16.4
MAG_TESLA_PER_LSB = 0.15e-6
CM_TO_M = 0.01
CENTIVOLT = 0.01
RECONNECT_S = 1.0
FEEDBACK_STALE_S = 1.0

# Late joiners (bool_toggle_node) learn the emergency stop state from the service's cached last event
STATE_SERVICE_QOS = QoSProfile(
    depth=2,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    liveliness=LivelinessPolicy.AUTOMATIC,
    liveliness_lease_duration=Duration(seconds=1),
)


def parse_feedback(line):
    """The decoded T=1001 frame in a raw serial line, or None for anything else."""
    try:
        frame = json.loads(line.decode('utf-8', errors='ignore'))
    except ValueError:
        return None
    if not isinstance(frame, dict) or frame.get('T') != FEEDBACK:
        return None
    return frame


class WheelOdometry:
    """Dead reckoning from the cumulative left and right track distances."""

    def __init__(self, track_width):
        self.track_width = track_width
        self.x = self.y = self.yaw = 0.0
        self.vx = self.wz = 0.0
        self._last = None

    def update(self, left, right, stamp):
        """Integrate the new distances (m); stamp is in seconds."""
        if self._last is not None:
            last_left, last_right, last_stamp = self._last
            dt = stamp - last_stamp
            d_left, d_right = left - last_left, right - last_right
            distance = (d_left + d_right) / 2.0
            d_yaw = (d_right - d_left) / self.track_width
            self.x += distance * math.cos(self.yaw + d_yaw / 2.0)
            self.y += distance * math.sin(self.yaw + d_yaw / 2.0)
            self.yaw += d_yaw
            if dt > 0.0:
                self.vx, self.wz = distance / dt, d_yaw / dt
        self._last = (left, right, stamp)


class Esp32Node(Node):
    """Serial bridge between the ESP32 control board and ROS 2."""

    def __init__(self, **kwargs):
        super().__init__('esp32_node', **kwargs)
        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('imu_frame', 'base_imu_link')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('publish_odom_tf', False)
        self.declare_parameter('track_width', 0.175)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('min_angular_velocity', 0.0)
        self.declare_parameter('battery_warn_voltage', 10.0)
        self.declare_parameter('battery_error_voltage', 9.0)
        self.declare_parameter('pan_joint', 'pt_base_link_to_pt_link1')
        self.declare_parameter('tilt_joint', 'pt_link1_to_pt_link2')
        self.declare_parameter('pan_tilt_speed', 600)
        self.declare_parameter('pan_limit_deg', 180.0)
        self.declare_parameter('tilt_min_deg', -30.0)
        self.declare_parameter('tilt_max_deg', 90.0)

        self._imu_frame = self.get_parameter('imu_frame').value
        self._odom_frame = self.get_parameter('odom_frame').value
        self._base_frame = self.get_parameter('base_frame').value
        self._odometry = WheelOdometry(self.get_parameter('track_width').value)
        self._cmd_timeout = self.get_parameter('cmd_timeout').value
        self._min_angular = self.get_parameter('min_angular_velocity').value
        self._last_cmd = None
        self._moving = False
        self._last_feedback = None
        self._estopped = False
        self._voltage = None

        self._imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self._mag_pub = self.create_publisher(MagneticField, 'imu/mag', 10)
        self._battery_pub = self.create_publisher(BatteryState, 'battery_state', 10)
        self._odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self._diagnostics_pub = self.create_publisher(DiagnosticArray, 'diagnostics', 10)
        self._tf = TransformBroadcaster(self) if self.get_parameter('publish_odom_tf').value else None

        self.create_subscription(TwistStamped, 'cmd_vel', self._cmd_vel_cb, 10)
        self.create_subscription(JointState, 'pan_tilt/command', self._pan_tilt_cb, 10)
        self.create_subscription(Float32MultiArray, 'led_ctrl', self._led_cb, 10)
        self._estop_srv = self.create_service(SetBool, 'emergency_stop', self._estop_cb)
        self._estop_srv.configure_introspection(
            self.get_clock(), STATE_SERVICE_QOS, ServiceIntrospectionState.CONTENTS)
        self.create_timer(0.1, self._watchdog)
        self.create_timer(1.0, self._publish_diagnostics)

        self._serial = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._reader = threading.Thread(target=self._read_loop, daemon=True)
        self._reader.start()

    # -- serial --------------------------------------------------------------

    def _open_serial(self):
        return serial.serial_for_url(
            self.get_parameter('port').value, self.get_parameter('baudrate').value, timeout=0.1)

    def _connect(self):
        try:
            port = self._open_serial()
        except (serial.SerialException, OSError) as error:
            self.get_logger().warning(f'Cannot open the ESP32 port: {error}', throttle_duration_sec=10.0)
            return False
        with self._lock:
            self._serial = port
        self.get_logger().info('ESP32 port open')
        return True

    def _disconnect(self):
        with self._lock:
            port, self._serial = self._serial, None
        if port is not None:
            try:
                port.close()
            except (serial.SerialException, OSError):
                pass

    def _read_loop(self):
        while not self._stop.is_set():
            if self._serial is None and not self._connect():
                self._stop.wait(RECONNECT_S)
                continue
            try:
                line = self._serial.readline()
            except (serial.SerialException, OSError, AttributeError) as error:
                self.get_logger().warning(f'ESP32 port lost: {error}')
                self._disconnect()
                continue
            frame = parse_feedback(line) if line else None
            if frame is not None:
                self._handle_feedback(frame)

    def _send(self, payload):
        """Write one JSON command; False when the port is not open."""
        data = (json.dumps(payload) + '\n').encode()
        with self._lock:
            if self._serial is None:
                return False
            try:
                self._serial.write(data)
            except (serial.SerialException, OSError) as error:
                self.get_logger().warning(f'ESP32 write failed: {error}')
                return False
        return True

    # -- feedback ------------------------------------------------------------

    def _handle_feedback(self, frame):
        try:
            self._publish_feedback(frame)
        except (KeyError, TypeError, ValueError):
            self.get_logger().warning('Malformed ESP32 feedback frame', throttle_duration_sec=10.0)

    def _publish_feedback(self, frame):
        now = self.get_clock().now()
        stamp = now.to_msg()

        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, self._imu_frame
        imu.orientation_covariance[0] = -1.0
        imu.linear_acceleration.x = GRAVITY * float(frame['ax']) / ACCEL_LSB_PER_G
        imu.linear_acceleration.y = GRAVITY * float(frame['ay']) / ACCEL_LSB_PER_G
        imu.linear_acceleration.z = GRAVITY * float(frame['az']) / ACCEL_LSB_PER_G
        imu.angular_velocity.x = math.radians(float(frame['gx']) / GYRO_LSB_PER_DPS)
        imu.angular_velocity.y = math.radians(float(frame['gy']) / GYRO_LSB_PER_DPS)
        imu.angular_velocity.z = math.radians(float(frame['gz']) / GYRO_LSB_PER_DPS)

        mag = MagneticField()
        mag.header.stamp, mag.header.frame_id = stamp, self._imu_frame
        mag.magnetic_field.x = float(frame['mx']) * MAG_TESLA_PER_LSB
        mag.magnetic_field.y = float(frame['my']) * MAG_TESLA_PER_LSB
        mag.magnetic_field.z = float(frame['mz']) * MAG_TESLA_PER_LSB

        battery = BatteryState()
        battery.header.stamp = stamp
        battery.voltage = float(frame['v']) * CENTIVOLT
        battery.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        battery.present = True
        self._voltage = battery.voltage
        self._last_feedback = time.monotonic()

        self._odometry.update(
            float(frame['odl']) * CM_TO_M, float(frame['odr']) * CM_TO_M, now.nanoseconds * 1e-9)

        self._imu_pub.publish(imu)
        self._mag_pub.publish(mag)
        self._battery_pub.publish(battery)
        self._publish_odom(stamp)

    def _publish_odom(self, stamp):
        odometry = self._odometry
        qz, qw = math.sin(odometry.yaw / 2.0), math.cos(odometry.yaw / 2.0)
        message = Odometry()
        message.header.stamp, message.header.frame_id = stamp, self._odom_frame
        message.child_frame_id = self._base_frame
        message.pose.pose.position.x, message.pose.pose.position.y = odometry.x, odometry.y
        message.pose.pose.orientation.z, message.pose.pose.orientation.w = qz, qw
        message.twist.twist.linear.x, message.twist.twist.angular.z = odometry.vx, odometry.wz
        for index, value in ((0, 1e-3), (7, 1e-3), (14, 1e6), (21, 1e6), (28, 1e6), (35, 1e-2)):
            message.pose.covariance[index] = value
            message.twist.covariance[index] = value
        self._odom_pub.publish(message)

        if self._tf is not None:
            transform = TransformStamped()
            transform.header = message.header
            transform.child_frame_id = self._base_frame
            transform.transform.translation.x = odometry.x
            transform.transform.translation.y = odometry.y
            transform.transform.rotation.z, transform.transform.rotation.w = qz, qw
            self._tf.sendTransform(transform)

    def _publish_diagnostics(self):
        port = self.get_parameter('port').value
        age = None if self._last_feedback is None else time.monotonic() - self._last_feedback
        link = DiagnosticStatus(name='ESP32: serial', hardware_id=port)
        if self._serial is None:
            link.level, link.message = DiagnosticStatus.ERROR, 'Port not open'
        elif age is None or age > FEEDBACK_STALE_S:
            link.level, link.message = DiagnosticStatus.WARN, 'No feedback from the board'
        else:
            link.level, link.message = DiagnosticStatus.OK, 'Receiving feedback'
        link.values = [KeyValue(key='feedback_age_s', value='' if age is None else f'{age:.2f}')]

        battery = DiagnosticStatus(name='ESP32: battery', hardware_id=port)
        warn = self.get_parameter('battery_warn_voltage').value
        error = self.get_parameter('battery_error_voltage').value
        if self._voltage is None or age is None or age > FEEDBACK_STALE_S:
            battery.level, battery.message = DiagnosticStatus.STALE, 'No voltage reading'
        elif self._voltage < error:
            battery.level, battery.message = DiagnosticStatus.ERROR, 'Battery empty'
        elif self._voltage < warn:
            battery.level, battery.message = DiagnosticStatus.WARN, 'Battery low'
        else:
            battery.level, battery.message = DiagnosticStatus.OK, 'Battery OK'
        battery.values = [KeyValue(key='voltage_v', value='' if self._voltage is None else f'{self._voltage:.2f}')]

        stop = DiagnosticStatus(name='ESP32: emergency stop', hardware_id=port)
        if self._estopped:
            stop.level, stop.message = DiagnosticStatus.WARN, 'Engaged: cmd_vel is ignored'
        else:
            stop.level, stop.message = DiagnosticStatus.OK, 'Released'

        message = DiagnosticArray(status=[link, battery, stop])
        message.header.stamp = self.get_clock().now().to_msg()
        self._diagnostics_pub.publish(message)

    # -- commands ------------------------------------------------------------

    def _estop_cb(self, request, response):
        """Engage or release the emergency stop; engaging stops the tracks at once."""
        self._estopped = request.data
        self._moving = False
        if self._estopped:
            self._send({'T': CMD_VEL, 'X': 0.0, 'Z': 0.0})
        response.success = True
        response.message = 'Emergency stop engaged' if self._estopped else 'Emergency stop released'
        self.get_logger().warning(response.message)
        return response

    def _cmd_vel_cb(self, msg):
        if self._estopped:
            return
        linear, angular = msg.twist.linear.x, msg.twist.angular.z
        if linear == 0.0 and angular != 0.0 and abs(angular) < self._min_angular:
            angular = math.copysign(self._min_angular, angular)
        self._last_cmd = time.monotonic()
        self._moving = linear != 0.0 or angular != 0.0
        self._send({'T': CMD_VEL, 'X': linear, 'Z': angular})

    def _watchdog(self):
        """Stop the tracks when cmd_vel goes quiet."""
        if self._moving and time.monotonic() - self._last_cmd > self._cmd_timeout:
            self._moving = False
            self._send({'T': CMD_VEL, 'X': 0.0, 'Z': 0.0})

    def _pan_tilt_cb(self, msg):
        pan_joint = self.get_parameter('pan_joint').value
        tilt_joint = self.get_parameter('tilt_joint').value
        if pan_joint not in msg.name or tilt_joint not in msg.name:
            self.get_logger().warning(
                f'pan_tilt/command needs the joints {pan_joint} and {tilt_joint}',
                throttle_duration_sec=10.0)
            return
        pan_limit = self.get_parameter('pan_limit_deg').value
        pan = math.degrees(msg.position[msg.name.index(pan_joint)])
        tilt = math.degrees(msg.position[msg.name.index(tilt_joint)])
        speed = self.get_parameter('pan_tilt_speed').value
        self._send({
            'T': CMD_PAN_TILT,
            'X': max(-pan_limit, min(pan_limit, pan)),
            'Y': max(self.get_parameter('tilt_min_deg').value,
                     min(self.get_parameter('tilt_max_deg').value, tilt)),
            'SX': speed,
            'SY': speed,
        })

    def _led_cb(self, msg):
        if len(msg.data) < 2:
            self.get_logger().warning('led_ctrl needs [IO4, IO5]', throttle_duration_sec=10.0)
            return
        self._send({'T': CMD_LED, 'IO4': msg.data[0], 'IO5': msg.data[1]})

    def destroy_node(self):
        """Stop the tracks and close the port."""
        self._stop.set()
        self._send({'T': CMD_VEL, 'X': 0.0, 'Z': 0.0})
        self._reader.join(timeout=2.0)
        self._disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = Esp32Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
