#!/usr/bin/env python3
"""
Node-level unit tests for beast_control's esp32_node.

The serial port is replaced by a fake and publishers by mocks: no hardware, no ROS graph.
"""

import json
import math
import time
from unittest.mock import MagicMock

import pytest
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import TwistStamped
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray
from std_srvs.srv import SetBool

from beast_control import esp32_node
from beast_control.esp32_node import Esp32Node, WheelOdometry, parse_feedback

FRAME = {'T': 1001, 'L': 0, 'R': 0, 'ax': 8192, 'ay': 0, 'az': -8192, 'gx': 164, 'gy': 0,
         'gz': -164, 'mx': 100, 'my': 0, 'mz': 0, 'odl': 100, 'odr': 100, 'v': 1190}


class FakeSerial:
    """Collects what the node writes; reads return nothing."""

    def __init__(self):
        self.lines = []

    def write(self, data):
        self.lines.append(json.loads(data))

    def readline(self):
        time.sleep(0.05)
        return b''

    def close(self):
        pass


@pytest.fixture
def make_node(monkeypatch):
    """Build nodes with a fake serial port and mocked publishers; destroy them afterwards."""
    nodes = []
    fake = FakeSerial()
    monkeypatch.setattr(Esp32Node, '_open_serial', lambda self: fake)

    def make(**parameters):
        node = Esp32Node(parameter_overrides=[Parameter(k, value=v) for k, v in parameters.items()])
        for name in ('_imu_pub', '_mag_pub', '_battery_pub', '_odom_pub', '_diagnostics_pub'):
            setattr(node, name, MagicMock())
        deadline = time.monotonic() + 2.0
        while node._serial is None and time.monotonic() < deadline:
            time.sleep(0.01)
        fake.lines.clear()
        nodes.append(node)
        return node, fake

    yield make
    for node in nodes:
        node.destroy_node()


def _twist(linear=0.0, angular=0.0):
    msg = TwistStamped()
    msg.twist.linear.x, msg.twist.angular.z = linear, angular
    return msg


# ── parse_feedback ────────────────────────────────────────────────────────────

class TestParseFeedback:
    def test_feedback_frame(self):
        assert parse_feedback(json.dumps(FRAME).encode() + b'\n') == FRAME

    @pytest.mark.parametrize('line', [b'', b'\n', b'not json\n', b'[1, 2]\n', b'{"T": 1002}\n',
                                      b'{"no_t": 1}\n', b'\xff\xfe\n'])
    def test_anything_else_is_ignored(self, line):
        assert parse_feedback(line) is None


# ── WheelOdometry ─────────────────────────────────────────────────────────────

class TestWheelOdometry:
    def test_first_frame_is_the_baseline(self):
        odometry = WheelOdometry(0.175)
        odometry.update(5.0, 5.0, 1.0)
        assert (odometry.x, odometry.y, odometry.yaw) == (0.0, 0.0, 0.0)

    def test_straight_line(self):
        odometry = WheelOdometry(0.175)
        odometry.update(0.0, 0.0, 0.0)
        odometry.update(0.1, 0.1, 0.5)
        assert odometry.x == pytest.approx(0.1)
        assert odometry.y == pytest.approx(0.0)
        assert odometry.vx == pytest.approx(0.2)
        assert odometry.wz == pytest.approx(0.0)

    def test_turn_in_place(self):
        odometry = WheelOdometry(0.2)
        odometry.update(0.0, 0.0, 0.0)
        odometry.update(-0.05, 0.05, 1.0)
        assert odometry.yaw == pytest.approx(0.5)
        assert odometry.x == pytest.approx(0.0)
        assert odometry.wz == pytest.approx(0.5)

    def test_heading_rotates_the_next_step(self):
        odometry = WheelOdometry(0.2)
        odometry.update(0.0, 0.0, 0.0)
        odometry.update(-math.pi * 0.05, math.pi * 0.05, 1.0)  # quarter turn left
        odometry.update(-math.pi * 0.05 + 1.0, math.pi * 0.05 + 1.0, 2.0)
        assert odometry.x == pytest.approx(0.0, abs=1e-9)
        assert odometry.y == pytest.approx(1.0)

    def test_repeated_stamp_keeps_the_velocity(self):
        odometry = WheelOdometry(0.175)
        odometry.update(0.0, 0.0, 0.0)
        odometry.update(0.1, 0.1, 1.0)
        odometry.update(0.2, 0.2, 1.0)
        assert odometry.vx == pytest.approx(0.1)


# ── feedback -> messages ──────────────────────────────────────────────────────

class TestFeedback:
    def test_imu_scaling(self, make_node):
        node, _ = make_node()
        node._handle_feedback(FRAME)
        imu = node._imu_pub.publish.call_args[0][0]
        assert imu.header.frame_id == 'base_imu_link'
        assert imu.linear_acceleration.x == pytest.approx(9.8)
        assert imu.linear_acceleration.z == pytest.approx(-9.8)
        assert imu.angular_velocity.x == pytest.approx(math.radians(10.0))
        assert imu.angular_velocity.z == pytest.approx(-math.radians(10.0))
        assert imu.orientation_covariance[0] == -1.0

    def test_magnetometer_is_in_tesla(self, make_node):
        node, _ = make_node()
        node._handle_feedback(FRAME)
        mag = node._mag_pub.publish.call_args[0][0]
        assert mag.magnetic_field.x == pytest.approx(15e-6)

    def test_battery_voltage(self, make_node):
        node, _ = make_node()
        node._handle_feedback(FRAME)
        assert node._battery_pub.publish.call_args[0][0].voltage == pytest.approx(11.9)

    def test_odometry_uses_the_configured_frames(self, make_node):
        node, _ = make_node(odom_frame='robot1/odom', base_frame='robot1/base_footprint',
                            imu_frame='robot1/base_imu_link')
        node._handle_feedback(FRAME)
        node._handle_feedback({**FRAME, 'odl': 110, 'odr': 110})
        odom = node._odom_pub.publish.call_args[0][0]
        assert odom.header.frame_id == 'robot1/odom'
        assert odom.child_frame_id == 'robot1/base_footprint'
        assert odom.pose.pose.position.x == pytest.approx(0.1)
        assert node._imu_pub.publish.call_args[0][0].header.frame_id == 'robot1/base_imu_link'

    def test_malformed_frame_publishes_nothing(self, make_node):
        node, _ = make_node()
        node._handle_feedback({'T': 1001, 'ax': 'bad'})
        node._imu_pub.publish.assert_not_called()


# ── commands ──────────────────────────────────────────────────────────────────

class TestCommands:
    def test_cmd_vel(self, make_node):
        node, fake = make_node()
        node._cmd_vel_cb(_twist(0.2, -0.5))
        assert fake.lines == [{'T': 13, 'X': 0.2, 'Z': -0.5}]

    def test_min_angular_velocity_applies_when_turning_in_place(self, make_node):
        node, fake = make_node(min_angular_velocity=0.2)
        node._cmd_vel_cb(_twist(0.0, -0.05))
        node._cmd_vel_cb(_twist(0.1, 0.05))
        node._cmd_vel_cb(_twist(0.0, 0.0))
        assert [(c['X'], c['Z']) for c in fake.lines] == [(0.0, -0.2), (0.1, 0.05), (0.0, 0.0)]

    def test_watchdog_stops_the_tracks_once(self, make_node):
        node, fake = make_node(cmd_timeout=0.05)
        node._cmd_vel_cb(_twist(0.2, 0.0))
        node._watchdog()
        assert len(fake.lines) == 1
        time.sleep(0.1)
        node._watchdog()
        node._watchdog()
        assert fake.lines[1:] == [{'T': 13, 'X': 0.0, 'Z': 0.0}]

    def test_pan_tilt_in_degrees(self, make_node):
        node, fake = make_node(pan_tilt_speed=300)
        msg = JointState(name=['pt_link1_to_pt_link2', 'pt_base_link_to_pt_link1'],
                         position=[math.radians(45.0), math.radians(-90.0)])
        node._pan_tilt_cb(msg)
        command = fake.lines[0]
        assert command['T'] == 134
        assert command['X'] == pytest.approx(-90.0)
        assert command['Y'] == pytest.approx(45.0)
        assert (command['SX'], command['SY']) == (300, 300)

    def test_pan_tilt_is_clamped(self, make_node):
        node, fake = make_node()
        node._pan_tilt_cb(JointState(name=['pt_base_link_to_pt_link1', 'pt_link1_to_pt_link2'],
                                     position=[math.radians(270.0), math.radians(-80.0)]))
        assert (fake.lines[0]['X'], fake.lines[0]['Y']) == (180.0, -30.0)

    def test_pan_tilt_needs_both_joints(self, make_node):
        node, fake = make_node()
        node._pan_tilt_cb(JointState(name=['pt_base_link_to_pt_link1'], position=[0.0]))
        assert fake.lines == []

    def test_led(self, make_node):
        node, fake = make_node()
        node._led_cb(Float32MultiArray(data=[255.0, 0.0]))
        node._led_cb(Float32MultiArray(data=[1.0]))
        assert fake.lines == [{'T': 132, 'IO4': 255.0, 'IO5': 0.0}]


# ── connection ────────────────────────────────────────────────────────────────

class TestConnection:
    def test_send_without_a_port_reports_failure(self, make_node):
        node, _ = make_node()
        node._disconnect()
        assert node._send({'T': 13, 'X': 0.0, 'Z': 0.0}) is False

    def test_unavailable_port_does_not_crash(self, monkeypatch):
        def refuse(self):
            raise esp32_node.serial.SerialException('no such port')

        monkeypatch.setattr(Esp32Node, '_open_serial', refuse)
        node = Esp32Node()
        try:
            time.sleep(0.2)
            assert node._serial is None
            node._cmd_vel_cb(_twist(0.1, 0.0))
        finally:
            node.destroy_node()


# ── diagnostics ───────────────────────────────────────────────────────────────

class TestDiagnostics:
    def _statuses(self, node):
        node._publish_diagnostics()
        return {s.name: s for s in node._diagnostics_pub.publish.call_args[0][0].status}

    def test_before_any_feedback(self, make_node):
        node, _ = make_node()
        statuses = self._statuses(node)
        assert statuses['ESP32: serial'].level == DiagnosticStatus.WARN
        assert statuses['ESP32: battery'].level == DiagnosticStatus.STALE

    def test_healthy(self, make_node):
        node, _ = make_node()
        node._handle_feedback(FRAME)
        statuses = self._statuses(node)
        assert statuses['ESP32: serial'].level == DiagnosticStatus.OK
        assert statuses['ESP32: battery'].level == DiagnosticStatus.OK
        assert statuses['ESP32: battery'].values[0].value == '11.90'

    @pytest.mark.parametrize('centivolts, level', [(1190, DiagnosticStatus.OK),
                                                   (990, DiagnosticStatus.WARN),
                                                   (890, DiagnosticStatus.ERROR)])
    def test_battery_levels(self, make_node, centivolts, level):
        node, _ = make_node()
        node._handle_feedback({**FRAME, 'v': centivolts})
        assert self._statuses(node)['ESP32: battery'].level == level

    def test_feedback_goes_stale(self, make_node):
        node, _ = make_node()
        node._handle_feedback(FRAME)
        node._last_feedback -= 5.0
        statuses = self._statuses(node)
        assert statuses['ESP32: serial'].level == DiagnosticStatus.WARN
        assert statuses['ESP32: battery'].level == DiagnosticStatus.STALE

    def test_closed_port_is_an_error(self, make_node):
        node, _ = make_node()
        node._disconnect()
        assert self._statuses(node)['ESP32: serial'].level == DiagnosticStatus.ERROR


# ── emergency stop ────────────────────────────────────────────────────────────

class TestEmergencyStop:
    def _call(self, node, engaged):
        return node._estop_cb(SetBool.Request(data=engaged), SetBool.Response())

    def test_engaging_stops_the_tracks_and_blocks_commands(self, make_node):
        node, fake = make_node()
        node._cmd_vel_cb(_twist(0.2, 0.0))
        fake.lines.clear()
        assert self._call(node, True).success
        assert fake.lines == [{'T': 13, 'X': 0.0, 'Z': 0.0}]
        node._cmd_vel_cb(_twist(0.2, 0.0))
        assert fake.lines == [{'T': 13, 'X': 0.0, 'Z': 0.0}]

    def test_releasing_accepts_commands_again(self, make_node):
        node, fake = make_node()
        self._call(node, True)
        self._call(node, False)
        fake.lines.clear()
        node._cmd_vel_cb(_twist(0.2, 0.0))
        assert fake.lines == [{'T': 13, 'X': 0.2, 'Z': 0.0}]

    def test_diagnostics_show_the_state(self, make_node):
        node, _ = make_node()
        node._publish_diagnostics()
        status = {s.name: s for s in node._diagnostics_pub.publish.call_args[0][0].status}
        assert status['ESP32: emergency stop'].level == DiagnosticStatus.OK
        self._call(node, True)
        node._publish_diagnostics()
        status = {s.name: s for s in node._diagnostics_pub.publish.call_args[0][0].status}
        assert status['ESP32: emergency stop'].level == DiagnosticStatus.WARN

    def test_service_exists(self, make_node):
        node, _ = make_node()
        assert 'emergency_stop' in [name.lstrip('/') for name, _ in node.get_service_names_and_types()]
