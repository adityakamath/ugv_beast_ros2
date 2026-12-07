from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('beast_description')
    xacro_file = PathJoinSubstitution([pkg, 'urdf', 'base.urdf.xacro'])
    rviz_config = PathJoinSubstitution([pkg, 'rviz', 'view_description.rviz'])

    sensor_args = ['lidar', 'camera', 'camera_3d', 'pan_tilt']
    xacro_cmd = [FindExecutable(name='xacro'), ' ', xacro_file]
    for arg in sensor_args:
        xacro_cmd += [f' {arg}:=', LaunchConfiguration(arg)]
    robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

    use_gui = LaunchConfiguration('use_joint_state_publisher_gui')

    return LaunchDescription([
        *[DeclareLaunchArgument(a, default_value='false', description=f'Add the {a} option') for a in sensor_args],
        DeclareLaunchArgument('use_joint_state_publisher_gui', default_value='false',
                              description='Whether to launch joint_state_publisher GUI'),
        DeclareLaunchArgument('use_rviz', default_value='false', description='Whether to launch RViz2'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=IfCondition(use_gui)),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             condition=UnlessCondition(use_gui)),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', rviz_config], condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
