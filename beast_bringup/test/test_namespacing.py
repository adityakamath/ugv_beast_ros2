"""Every frame a launch file names gets the namespace's prefix; an empty namespace changes nothing."""
import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[2]
HARDWARE = ROOT / 'beast_bringup/config/hardware.yaml'


def _actions(path, **arguments):
    spec = importlib.util.spec_from_file_location(path.replace('/', '_'), ROOT / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update({'hardware_config': str(HARDWARE), **arguments})
    return module.launch_setup(context)


def _parameters(node):
    found = {}
    for params in node._Node__parameters:
        if not isinstance(params, dict):
            continue
        for key, value in params.items():
            if isinstance(value, (bool, int, float)):
                found[''.join(part.text for part in key)] = value
            elif isinstance(value, (tuple, list)):
                found[''.join(part.text for part in key)] = yaml.safe_load(''.join(part.text for part in value))
    return found


def _group(actions):
    return next(a for a in actions if type(a).__name__ == 'GroupAction')._GroupAction__actions


def _node(actions, executable):
    return next(a for a in actions if isinstance(a, Node) and a.node_executable == executable)


@pytest.mark.parametrize('prefix', ['', 'robot1/', 'fleet/robot1/'])
class TestFramePrefix:
    def test_esp32_node(self, prefix):
        found = _parameters(_node(_actions('beast_control/launch/control.launch.py', frame_prefix=prefix), 'esp32_node'))
        assert found['imu_frame'] == f'{prefix}base_imu_link'
        assert found['odom_frame'] == f'{prefix}odom'
        assert found['base_frame'] == f'{prefix}base_footprint'

    def test_robot_state_publisher(self, prefix):
        actions = _actions('beast_control/launch/control.launch.py', frame_prefix=prefix)
        assert _parameters(_node(actions, 'robot_state_publisher'))['frame_prefix'] == prefix

    def test_twist_switch(self, prefix):
        actions = _actions('beast_control/launch/control.launch.py', frame_prefix=prefix)
        assert _parameters(_node(actions, 'control_support_node'))['frame_id'] == f'{prefix}base_link'

    def test_laser(self, prefix):
        found = _parameters(_node(_actions('beast_bringup/launch/laser.launch.py', frame_prefix=prefix), 'ldlidar_ros2_node'))
        assert found['frame_id'] == f'{prefix}laser_frame'

    def test_ekf(self, prefix):
        found = _parameters(_node(_actions('beast_navigation/launch/ekf.launch.py', frame_prefix=prefix), 'ekf_node'))
        assert found['odom_frame'] == f'{prefix}odom'
        assert found['base_link_frame_output'] == f'{prefix}base_footprint'


def test_top_level_launch_passes_the_prefix_to_every_include():
    actions = _actions('beast_bringup/launch/beast.launch.py', namespace='robot1')
    includes = [a for a in _group(actions) if type(a).__name__ == 'IncludeLaunchDescription']
    assert includes
    for include in includes:
        assert dict(include.launch_arguments)['frame_prefix'] == 'robot1/'


def test_empty_namespace_leaves_the_names_alone():
    actions = _actions('beast_bringup/launch/beast.launch.py', namespace='')
    includes = [a for a in _group(actions) if type(a).__name__ == 'IncludeLaunchDescription']
    assert includes
    for include in includes:
        assert dict(include.launch_arguments)['frame_prefix'] == ''
