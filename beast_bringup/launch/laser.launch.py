#!/usr/bin/env python3
"""
Launch the LD19/LD06 laser scanner for the Beast.

Starts ldlidar_ros2_node with configuration from laser.yaml. The LiDAR plugs into the ESP32 control
board, which passes it to the Raspberry Pi over USB-C (/dev/ttyACM0).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    """Launch ldlidar_ros2_node with the frame under the TF prefix."""
    prefix = LaunchConfiguration('frame_prefix').perform(context)
    config_file = PathJoinSubstitution([FindPackageShare('beast_bringup'), 'config', 'laser.yaml'])
    return [Node(
        package='ldlidar_ros2',
        executable='ldlidar_ros2_node',
        name='laser_node',
        output='log',
        respawn=True,
        respawn_delay=2.0,
        parameters=[config_file, {'frame_id': f'{prefix}laser_frame'}],
    )]


def generate_launch_description():
    """Declare frame_prefix and launch the laser stack via launch_setup."""
    return LaunchDescription([
        DeclareLaunchArgument('frame_prefix', default_value='',
                              description='TF frame prefix, e.g. robot1/; set by beast.launch.py.'),
        OpaqueFunction(function=launch_setup),
    ])
