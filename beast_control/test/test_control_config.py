"""Config files of beast_control and the velocity path they share with beast_navigation."""
from pathlib import Path

import yaml

SOURCE = Path(__file__).resolve().parents[1]
ROOT = SOURCE.parent


def _load(path):
    return yaml.safe_load(path.read_text())


def _esp32():
    return _load(SOURCE / 'config/esp32.yaml')['/**/esp32_node']['ros__parameters']


class TestEsp32Yaml:
    def test_serial_settings(self):
        parameters = _esp32()
        assert parameters['port'] == '/dev/ttyAMA0'
        assert isinstance(parameters['baudrate'], int) and parameters['baudrate'] > 0

    def test_geometry_and_timeouts_are_positive(self):
        parameters = _esp32()
        assert parameters['track_width'] > 0 and parameters['cmd_timeout'] > 0
        assert parameters['min_angular_velocity'] >= 0

    def test_battery_thresholds_are_ordered(self):
        parameters = _esp32()
        assert 0 < parameters['battery_error_voltage'] < parameters['battery_warn_voltage']

    def test_pan_tilt_limits_match_the_urdf(self):
        parameters = _esp32()
        urdf = (ROOT / 'beast_description/urdf/pan_tilt.module.xacro').read_text()
        assert parameters['pan_joint'] in urdf and parameters['tilt_joint'] in urdf
        assert parameters['tilt_min_deg'] < parameters['tilt_max_deg']
        assert 0 < parameters['pan_limit_deg'] <= 180

    def test_odometry_transform_is_off_because_the_ekf_publishes_it(self):
        assert _esp32()['publish_odom_tf'] is False


class TestVelocityPath:
    """cmd_vel_teleop -> twist switch -> cmd_vel_presafety -> collision monitor -> cmd_vel."""

    def test_twist_switch_feeds_the_collision_monitor(self):
        switch = _load(SOURCE / 'config/twist_switch.yaml')['/**/twist_switch_node']['ros__parameters']
        nav2 = _load(ROOT / 'beast_navigation/config/nav2/nav2.yaml')['/**/collision_monitor']['ros__parameters']
        assert switch['output_topic'] == nav2['cmd_vel_in_topic']

    def test_collision_monitor_feeds_the_esp32_node(self):
        nav2 = _load(ROOT / 'beast_navigation/config/nav2/nav2.yaml')['/**/collision_monitor']['ros__parameters']
        source = (SOURCE / 'beast_control/esp32_node.py').read_text()
        assert f"'{nav2['cmd_vel_out_topic']}'" in source

    def test_nav2_output_is_the_switched_input(self):
        switch = _load(SOURCE / 'config/twist_switch.yaml')['/**/twist_switch_node']['ros__parameters']
        launch = (ROOT / 'beast_navigation/launch/nav2.launch.py').read_text()
        assert switch['input_topic_switched'] == 'cmd_vel_smoothed' and 'cmd_vel_smoothed' in launch

    def test_teleop_publishes_the_default_input(self):
        switch = _load(SOURCE / 'config/twist_switch.yaml')['/**/twist_switch_node']['ros__parameters']
        teleop = _load(SOURCE / 'config/base_teleop.yaml')['/**/joy_teleop']['ros__parameters']
        assert teleop['teleop']['topic_name'] == switch['input_topic_default']

    def test_collision_monitor_parameter_is_the_one_the_toggle_disables(self):
        toggle = _load(SOURCE / 'config/collision_toggle.yaml')['/**/collision_toggle_node']['ros__parameters']
        nav2 = _load(ROOT / 'beast_navigation/config/nav2/nav2.yaml')['/**/collision_monitor']['ros__parameters']
        polygon, parameter = toggle['parameter_name'].split('.')
        assert parameter in nav2[polygon] and polygon in nav2['polygons']


class TestToggles:
    def test_each_toggle_has_trigger_and_target_services(self):
        toggles = _load(SOURCE / 'config/toggles.yaml')['/**/bool_toggle_node']['ros__parameters']
        for name in toggles['toggles']:
            assert {'trigger_service', 'target_service', 'initial_state'} <= toggles[name].keys(), name

    def test_emergency_stop_target_is_a_service_of_esp32_node(self):
        toggles = _load(SOURCE / 'config/toggles.yaml')['/**/bool_toggle_node']['ros__parameters']
        assert f"'{toggles['emergency_stop']['target_service']}'" in (SOURCE / 'beast_control/esp32_node.py').read_text()
