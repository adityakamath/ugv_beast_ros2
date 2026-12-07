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


def _node_names(actions):
    return [a.node_executable for a in actions]


def test_declares_expected_arguments():
    from launch.actions import DeclareLaunchArgument

    names = {a.name for a in _launch_module().generate_launch_description().entities
             if isinstance(a, DeclareLaunchArgument)}
    assert {'frame_prefix', 'hardware_config'} <= names


def test_starts_robot_state_and_joint_state_publishers():
    actions = _setup({'hardware_config': str(_HARDWARE)})
    assert _node_names(actions) == ['robot_state_publisher', 'joint_state_publisher']


def _parameter(node, name):
    """A plain (non-description) parameter passed to a Node; launch_ros stores it as YAML text."""
    for params in node._Node__parameters:
        for key, value in params.items():
            if ''.join(s.text for s in key) == name:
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
