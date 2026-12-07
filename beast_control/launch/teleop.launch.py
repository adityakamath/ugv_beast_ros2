#!/usr/bin/env python3
"""Launch Beast's joystick teleop: joy_teleop, reading /joy from the Steam Deck's own joy_node.
Included unconditionally from control.launch.py."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _launch_arg_as_bool(context, name: str) -> bool:
    """Resolve a launch argument as a strict boolean."""
    value = LaunchConfiguration(name).perform(context).strip().lower()
    if value in ('true', '1'):
        return True
    if value in ('false', '0'):
        return False
    raise RuntimeError(
        f"[teleop.launch.py] Launch argument '{name}' must be true/false or 1/0, got {value!r}."
    )


def launch_setup(context):
    """Build joy_teleop for the base."""
    use_sim_time = _launch_arg_as_bool(context, 'use_sim_time')

    pkg_ctrl = FindPackageShare('beast_control').perform(context)
    prefix = LaunchConfiguration('frame_prefix').perform(context)

    teleop_node = Node(
        package='joy_teleop',
        executable='joy_teleop',
        name='joy_teleop',
        parameters=[
            f'{pkg_ctrl}/config/base_teleop.yaml',
            {'use_sim_time': use_sim_time},
            {'teleop.axis_mappings.header-frame_id.value': f'{prefix}base_link'},
        ],
        output='screen',
    )

    actions = [teleop_node]

    return actions


def generate_launch_description():
    """Declare teleop launch arguments and launch via launch_setup."""
    declared_arguments = [
        DeclareLaunchArgument('frame_prefix', default_value='',
                              description='TF frame prefix, e.g. robot1/; set by beast.launch.py.'),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use /clock from a simulator instead of system time.',
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
