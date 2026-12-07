"""Robot state for the Beast: the URDF for the selected hardware and its joint states."""

import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    hardware_config = LaunchConfiguration('hardware_config').perform(context)
    prefix = LaunchConfiguration('frame_prefix').perform(context)

    xacro = FindExecutable(name='xacro').perform(context)
    urdf = f"{get_package_share_directory('beast_description')}/urdf/base.urdf.xacro"
    xacro_cmd = shlex.join([xacro, urdf, f'hardware_config:={hardware_config}'])

    robot_description = {
        'robot_description': ParameterValue(Command([xacro_cmd]), value_type=str)
    }

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description, {'frame_prefix': prefix}],
        name='robot_state_publisher',
        output='both',
    )

    # Zero joint states for the wheels and the pan-tilt, so their frames are in TF
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='both',
    )

    return [robot_state_publisher, joint_state_publisher]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('frame_prefix', default_value='',
                              description='TF frame prefix, e.g. robot1/ (beast.launch.py sets it '
                                          'from namespace)'),
        DeclareLaunchArgument('hardware_config',
                              default_value=PathJoinSubstitution([
                                  FindPackageShare('beast_bringup'), 'config', 'hardware.yaml']),
                              description='Hardware profile YAML'),
        OpaqueFunction(function=launch_setup),
    ])
