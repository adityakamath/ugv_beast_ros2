#!/usr/bin/env python3
"""
Launch the robot_localization EKF node for the Beast.

Selects the EKF config file from the fusion_mode argument and starts ekf_node, which publishes
the odom -> base_footprint TF and odometry/filtered.

Launch arguments:
    fusion_mode  (default: base)
        base - fuse wheel odometry velocities + the gyro yaw rate (ekf.yaml)
        odom - fuse wheel odometry only; no IMU (ekf_odom.yaml)

    use_sim_time (default: false)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.substitutions import FindPackageShare

_EKF_CONFIGS = {
    'base': 'ekf.yaml',
    'odom': 'ekf_odom.yaml',
}


def ekf_config(fusion_mode):
    """Return the EKF config file for fusion_mode; beast.launch.py also calls this."""
    if fusion_mode not in _EKF_CONFIGS:
        raise RuntimeError(
            f"[ekf.launch.py] Unknown fusion_mode '{fusion_mode}'. "
            f"Valid values: {list(_EKF_CONFIGS)}"
        )
    return _EKF_CONFIGS[fusion_mode]


def _launch_arg_as_bool(context, name: str) -> bool:
    """Resolve a launch argument as a strict boolean."""
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value in ('true', '1'):
        return True
    if value in ('false', '0'):
        return False
    raise RuntimeError(
        f"[ekf.launch.py] Launch argument '{name}' must be true/false or 1/0, got {value!r}."
    )


def launch_setup(context, *args, **kwargs):
    """Build the ekf_node for the selected fusion_mode config file."""
    fusion_mode = LaunchConfiguration('fusion_mode').perform(context)
    use_sim_time = _launch_arg_as_bool(context, 'use_sim_time')
    prefix = LaunchConfiguration('frame_prefix').perform(context)

    nodes = [
        LifecycleNode(
            namespace='',
            autostart=True,
            package='robot_localization',
            executable='ekf_node',
            name='ekf_node',
            output='log',
            parameters=[
                PathJoinSubstitution([
                    FindPackageShare('beast_navigation'),
                    'config', 'robot_localization', ekf_config(fusion_mode),
                ]),
                {'use_sim_time': use_sim_time},
                {'map_frame': f'{prefix}map', 'odom_frame': f'{prefix}odom',
                 'base_link_frame': f'{prefix}base_footprint', 'world_frame': f'{prefix}odom',
                 'base_link_frame_output': f'{prefix}base_footprint'},
            ],
            arguments=['--ros-args', '--log-level', 'rclcpp:=ERROR'],
            remappings=[('/diagnostics', 'diagnostics')],
        ),
    ]
    if fusion_mode == 'base':  # ekf.yaml fuses the bias-free imu/data
        nodes.append(Node(package='beast_navigation', executable='gyro_bias_node', name='gyro_bias_node',
                          output='log', parameters=[{'use_sim_time': use_sim_time}]))
    return nodes


def generate_launch_description():
    """Declare the arguments and launch the EKF via launch_setup."""
    return LaunchDescription([
        DeclareLaunchArgument('fusion_mode', default_value='base',
                              description='EKF inputs: base (wheel odometry + gyro) or odom (wheel odometry only).'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the simulation clock.'),
        DeclareLaunchArgument('frame_prefix', default_value='',
                              description='TF frame prefix, e.g. robot1/; set by beast.launch.py.'),
        OpaqueFunction(function=launch_setup),
    ])
