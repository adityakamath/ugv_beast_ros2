"""Top-level launch for the Beast: validates the hardware profile and starts the robot."""

import os
import re

import yaml
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace
from launch_ros.substitutions import FindPackageShare

HARDWARE_KEYS = ('lidar', 'camera', 'camera_3d', 'pan_tilt', 'imu', 'rpi5')


def _load_hardware(path):
    """Read the hardware profile; unknown keys and non-boolean values are rejected."""
    with open(path) as f:
        hardware = yaml.safe_load(f) or {}
    if not isinstance(hardware, dict):
        raise RuntimeError(f'[beast.launch.py] {path} must be a YAML mapping.')
    unknown = sorted(set(hardware) - set(HARDWARE_KEYS))
    if unknown:
        raise RuntimeError(
            f'[beast.launch.py] Unknown hardware keys in {path}: {unknown}. '
            f'Valid keys: {list(HARDWARE_KEYS)}.')
    for key, value in hardware.items():
        if not isinstance(value, bool):
            raise RuntimeError(
                f'[beast.launch.py] Hardware key {key!r} in {path} must be true or false, '
                f'got {value!r}.')
    return hardware


def launch_setup(context):
    """Build the robot's actions, placed under the robot namespace when one is set."""
    namespace = LaunchConfiguration('namespace').perform(context).strip('/')
    if not re.fullmatch(r'([A-Za-z][A-Za-z0-9_]*(/[A-Za-z][A-Za-z0-9_]*)*)?', namespace):
        raise RuntimeError(
            f"[beast.launch.py] Launch argument 'namespace' must be a valid ROS name "
            f'such as robot1, got {namespace!r}.')
    # The TF frame prefix is 'robot1/' for namespace robot1 and '' for none
    frame_prefix = os.path.join(namespace, '')
    return [GroupAction([
        PushRosNamespace(namespace),
        *_launch_actions(context, frame_prefix),
    ])]


def _launch_actions(context, prefix):
    hardware_config = LaunchConfiguration('hardware_config').perform(context)
    _load_hardware(hardware_config)

    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('beast_control'), 'launch', 'control.launch.py'])),
        launch_arguments={
            'hardware_config': hardware_config,
            'frame_prefix': prefix,
        }.items(),
    )
    return [control]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='',
                              description='Robot namespace (e.g. robot1): every node, topic, '
                                          'service and action moves under /<namespace>/ and TF '
                                          'frames get a <namespace>/ prefix. Empty (default) '
                                          'keeps the unnamespaced names.'),
        DeclareLaunchArgument('hardware_config',
                              default_value=PathJoinSubstitution([
                                  FindPackageShare('beast_bringup'), 'config', 'hardware.yaml']),
                              description='Hardware profile YAML; edit the default file or '
                                          'select another'),
        OpaqueFunction(function=launch_setup),
    ])
