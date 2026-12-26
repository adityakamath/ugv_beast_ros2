"""Control for the Beast: the ESP32 board interface, the URDF for the selected hardware and its joint states."""

import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from beast_mujoco.hardware_config import load_hardware_config
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def launch_setup(context):
    hardware_config = LaunchConfiguration('hardware_config').perform(context)
    hardware = load_hardware_config(hardware_config)
    prefix = LaunchConfiguration('frame_prefix').perform(context)
    odom_tf = LaunchConfiguration('enable_odom_tf').perform(context).strip().lower()
    if odom_tf not in ('true', 'false', '1', '0'):
        raise RuntimeError(f"[control.launch.py] Launch argument 'enable_odom_tf' must be true/false or 1/0, got {odom_tf!r}.")

    xacro = FindExecutable(name='xacro').perform(context)
    urdf = f"{get_package_share_directory('beast_description')}/urdf/base.urdf.xacro"
    xacro_cmd = shlex.join([xacro, urdf, f'hardware_config:={hardware_config}'])

    robot_description = {
        'robot_description': ParameterValue(Command([xacro_cmd]), value_type=str)
    }

    sim = LaunchConfiguration('sim').perform(context).strip().lower() in ('true', '1')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    clock = {'use_sim_time': use_sim_time.lower() in ('true', '1')}

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description, {'frame_prefix': prefix}, clock],
        name='robot_state_publisher',
        output='both',
    )

    # Zero joint states for the wheels and the pan-tilt, so their frames are in TF
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='both',
        parameters=[clock],
    )

    # Drive, pan-tilt and LED commands out; IMU, odometry and battery in
    esp32_node = Node(
        package='beast_control',
        executable='esp32_node',
        name='esp32_node',
        output='both',
        respawn=True,
        respawn_delay=2.0,
        parameters=[
            PathJoinSubstitution([FindPackageShare('beast_control'), 'config', 'esp32.yaml']),
            {'imu_frame': f'{prefix}base_imu_link',
             'odom_frame': f'{prefix}odom',
             'base_frame': f'{prefix}base_footprint',
             'publish_odom_tf': odom_tf in ('true', '1')},
        ],
    )

    # In simulation MuJoCo stands in for the board and the LiDAR; it is the source of /clock
    sim_node = Node(
        package='beast_mujoco',
        executable='sim_node',
        output='both',
        parameters=[{'scene': LaunchConfiguration('scene').perform(context), 'hardware_config': hardware_config}],
    )

    pkg_ctrl = get_package_share_directory('beast_control')
    teleop_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([f'{pkg_ctrl}/launch/teleop.launch.py']),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'frame_prefix': prefix,
        }.items(),
    )

    # bool_toggle_node + twist_switch_node + collision_toggle_node: one process. No name= here:
    # each node keeps its own hardcoded name in code (matching its own config section below).
    control_support_node = Node(
        package='beast_control',
        executable='control_support_node',
        output='log',
        parameters=[
            f'{pkg_ctrl}/config/toggles.yaml',
            f'{pkg_ctrl}/config/twist_switch.yaml',
            f'{pkg_ctrl}/config/collision_toggle.yaml',
            {'use_sim_time': use_sim_time.lower() in ('true', '1')},
            # Without a LiDAR there is no collision monitor, so commands go straight to the tracks.
            *([] if hardware['lidar'] else [{'output_topic': 'cmd_vel'}]),
            {'frame_id': f'{prefix}base_link'},
        ],
    )

    base = sim_node if sim else esp32_node
    return [robot_state_publisher, joint_state_publisher, base, teleop_include, control_support_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('frame_prefix', default_value='',
                              description='TF frame prefix, e.g. robot1/ (beast.launch.py sets it '
                                          'from namespace)'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use /clock from a simulator instead of system time'),
        DeclareLaunchArgument('enable_odom_tf', default_value='true',
                              description='Publish odom -> base_footprint from the wheel odometry; '
                                          'beast.launch.py turns it off because the EKF publishes it'),
        DeclareLaunchArgument('hardware_config',
                              default_value=PathJoinSubstitution([
                                  FindPackageShare('beast_bringup'), 'config', 'hardware.yaml']),
                              description='Hardware profile YAML'),
        DeclareLaunchArgument('sim', default_value='false',
                              description='Run sim_node in place of esp32_node'),
        DeclareLaunchArgument('scene', default_value='studio', description='sim only: MuJoCo scene'),
        OpaqueFunction(function=launch_setup),
    ])
