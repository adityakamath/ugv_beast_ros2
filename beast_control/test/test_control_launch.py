#!/usr/bin/env python3
"""
Tests for beast_control launch wiring.

These tests do NOT start any nodes - they only inspect what the launch file builds.
"""

import importlib.util
import subprocess
from pathlib import Path

import pytest
import yaml

_PKG = Path(__file__).resolve().parents[1]
_HARDWARE = _PKG.parent / 'beast_bringup' / 'config' / 'hardware.yaml'


def _launch_module():
    spec = importlib.util.spec_from_file_location('beast_control_launch',
                                                  _PKG / 'launch' / 'control.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _setup(overrides):
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument

    module = _launch_module()
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(overrides)
    return module.launch_setup(context)


def test_declares_expected_arguments():
    from launch.actions import DeclareLaunchArgument

    names = {a.name for a in _launch_module().generate_launch_description().entities
             if isinstance(a, DeclareLaunchArgument)}
    assert {'frame_prefix', 'hardware_config', 'enable_odom_tf', 'use_sim_time'} <= names


def test_starts_robot_state_joint_state_esp32_and_support_nodes():
    actions = _setup({'hardware_config': str(_HARDWARE)})
    names = [getattr(a, 'node_executable', 'include') for a in actions]
    assert names == ['robot_state_publisher', 'joint_state_publisher', 'esp32_node', 'include',
                     'control_support_node']


def _parameter(node, name):
    """A plain (non-description) parameter passed to a Node; launch_ros stores it as YAML text."""
    for params in node._Node__parameters:
        if not isinstance(params, dict):
            continue
        for key, value in params.items():
            if ''.join(s.text for s in key) == name:
                if isinstance(value, (bool, int, float)):
                    return value
                return yaml.safe_load(''.join(s.text for s in value))
    return None


@pytest.mark.parametrize('prefix', ['', 'robot1/'])
def test_frame_prefix_reaches_robot_state_publisher(prefix):
    actions = _setup({'hardware_config': str(_HARDWARE), 'frame_prefix': prefix})
    assert _parameter(actions[0], 'frame_prefix') == prefix


def test_robot_description_expands_with_the_profile(tmp_path):
    """The xacro the launch file runs expands for the shipped profile."""
    urdf = _PKG.parent / 'beast_description' / 'urdf' / 'base.urdf.xacro'
    result = subprocess.run(['xacro', str(urdf), f'hardware_config:={_HARDWARE}'],
                            capture_output=True, text=True, timeout=30)
    assert result.returncode == 0, result.stderr
    assert '<robot name="beast"' in result.stdout


@pytest.mark.parametrize('prefix', ['', 'robot1/'])
def test_frame_prefix_reaches_esp32_node(prefix):
    esp32 = _setup({'hardware_config': str(_HARDWARE), 'frame_prefix': prefix})[2]
    assert _parameter(esp32, 'imu_frame') == f'{prefix}base_imu_link'
    assert _parameter(esp32, 'odom_frame') == f'{prefix}odom'
    assert _parameter(esp32, 'base_frame') == f'{prefix}base_footprint'


def test_esp32_config_only_sets_declared_parameters(monkeypatch):
    """Every key in esp32.yaml is a parameter the node declares."""
    from rclpy.parameter import Parameter

    from beast_control.esp32_node import Esp32Node

    monkeypatch.setattr(Esp32Node, '_open_serial', lambda self: (_ for _ in ()).throw(OSError()))
    config = yaml.safe_load((_PKG / 'config' / 'esp32.yaml').read_text())
    values = config['/**/esp32_node']['ros__parameters']
    node = Esp32Node(parameter_overrides=[Parameter(k, value=v) for k, v in values.items()])
    try:
        assert set(values) <= set(node._parameters)
    finally:
        node.destroy_node()


@pytest.mark.parametrize('value, expected', [('true', True), ('false', False), ('1', True), ('0', False)])
def test_enable_odom_tf_reaches_esp32_node(value, expected):
    esp32 = _setup({'hardware_config': str(_HARDWARE), 'enable_odom_tf': value})[2]
    assert _parameter(esp32, 'publish_odom_tf') is expected


def test_enable_odom_tf_must_be_boolean():
    with pytest.raises(RuntimeError, match='true/false'):
        _setup({'hardware_config': str(_HARDWARE), 'enable_odom_tf': 'sometimes'})


def _support(overrides):
    actions = _setup({'hardware_config': str(_HARDWARE), **overrides})
    return next(a for a in actions if getattr(a, 'node_executable', '') == 'control_support_node')


def test_commands_go_through_the_collision_monitor_with_a_lidar():
    assert _parameter(_support({}), 'output_topic') is None  # twist_switch.yaml: cmd_vel_presafety


def test_commands_go_straight_to_the_tracks_without_a_lidar(tmp_path):
    hardware = tmp_path / 'hardware.yaml'
    hardware.write_text('lidar: false\n')
    actions = _setup({'hardware_config': str(hardware)})
    support = next(a for a in actions if getattr(a, 'node_executable', '') == 'control_support_node')
    assert _parameter(support, 'output_topic') == 'cmd_vel'


@pytest.mark.parametrize('prefix', ['', 'robot1/'])
def test_frame_prefix_reaches_the_twist_switch(prefix):
    assert _parameter(_support({'frame_prefix': prefix}), 'frame_id') == f'{prefix}base_link'


def test_no_joy_argument_is_declared():
    """The Steam Deck runs its own joy_node, so there is nothing to start here."""
    from launch.actions import DeclareLaunchArgument

    names = {a.name for a in _launch_module().generate_launch_description().entities
             if isinstance(a, DeclareLaunchArgument)}
    assert 'joy' not in names
