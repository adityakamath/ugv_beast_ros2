"""Launch the Beast base and the assemblies selected in hardware.yaml."""

import importlib.util
import os
import re

from ament_index_python.packages import get_package_share_directory
from beast_mujoco.hardware_config import load_hardware_config
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare

def _launch_arg_as_bool(context, name):
    """Resolve a launch argument as a strict boolean."""
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value in ('true', '1'):
        return True
    if value in ('false', '0'):
        return False
    raise RuntimeError(
        f"[beast.launch.py] Launch argument '{name}' must be true/false or 1/0, got {value!r}.")


def _load_launch_file(path):
    """Import another launch file, to run its argument checks before anything starts."""
    spec = importlib.util.spec_from_file_location(os.path.basename(path).replace('.', '_'), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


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
    """Validate arguments, then include control, the EKF and the configured sensors."""
    hardware_config = LaunchConfiguration('hardware_config').perform(context)
    hardware = load_hardware_config(hardware_config)
    fusion_mode = LaunchConfiguration('fusion_mode').perform(context)
    diagnostics = _launch_arg_as_bool(context, 'diagnostics')

    if not hardware['imu'] and fusion_mode == 'base':
        raise RuntimeError(
            "[beast.launch.py] imu: false in the hardware file requires fusion_mode:=odom "
            "(fusion_mode:='base' needs the IMU frame).")
    # Checked here, before any process starts
    navigation = os.path.join(get_package_share_directory('beast_navigation'), 'launch')
    _load_launch_file(os.path.join(navigation, 'ekf.launch.py')).ekf_config(fusion_mode)

    def include(package, path, arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare(package), 'launch', path])),
            launch_arguments=arguments.items(),
        )

    actions = [
        include('beast_control', 'control.launch.py', {
            'hardware_config': hardware_config,
            'frame_prefix': prefix,
            'enable_odom_tf': 'false',  # the EKF publishes odom -> base_footprint
        }),
        include('beast_navigation', 'ekf.launch.py', {'fusion_mode': fusion_mode, 'frame_prefix': prefix}),
    ]
    if hardware['lidar']:
        actions.append(include('beast_bringup', 'laser.launch.py', {'frame_prefix': prefix}))

    if diagnostics:
        analyzer_file = os.path.join(
            get_package_share_directory('beast_bringup'), 'config', 'diagnostic_aggregator.yaml')
        # The aggregator hardcodes absolute /diagnostics* names; relative is the same topic at the root.
        remappings = [(f'/{name}', name) for name in ('diagnostics', 'diagnostics_agg', 'diagnostics_toplevel_state')]
        actions.append(Node(
            package='diagnostic_aggregator', executable='aggregator_node', name='analyzers',
            output='log', parameters=[analyzer_file], remappings=remappings,
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='',
                              description='Robot namespace (e.g. robot1): every node, topic, '
                                          'service and action moves under /<namespace>/ and TF '
                                          'frames get a <namespace>/ prefix. Empty (default) '
                                          'keeps the unnamespaced names.'),
        DeclareLaunchArgument('fusion_mode', default_value='base',
                              description='EKF inputs: base (wheel odometry + gyro) or odom '
                                          '(wheel odometry only; required when imu is false)'),
        DeclareLaunchArgument('diagnostics', default_value='true',
                              description='Run the diagnostic aggregator for the top-level status'),
        DeclareLaunchArgument('hardware_config',
                              default_value=PathJoinSubstitution([
                                  FindPackageShare('beast_bringup'), 'config', 'hardware.yaml']),
                              description='Hardware profile YAML; edit the default file or '
                                          'select another'),
        OpaqueFunction(function=launch_setup),
    ])
