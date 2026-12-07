"""laser.launch.py starts the base LiDAR.

Calls the launch setup function directly with a fake context: no nodes are started.
"""
import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch_ros.actions import Node

SOURCE = Path(__file__).resolve().parents[1]


def _nodes(**arguments):
    spec = importlib.util.spec_from_file_location('laser_launch', SOURCE / 'launch/laser.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    context.launch_configurations.update({'frame_prefix': '', **arguments})
    return [node for node in module.launch_setup(context) if isinstance(node, Node)]


def _frame_id(node):
    for params in node._Node__parameters:
        if isinstance(params, dict):
            for key, value in params.items():
                if ''.join(s.text for s in key) == 'frame_id':
                    return yaml.safe_load(''.join(s.text for s in value))


def test_starts_the_ldlidar_node():
    (node,) = _nodes()
    assert node.node_executable == 'ldlidar_ros2_node'
    assert node.node_package == 'ldlidar_ros2'


@pytest.mark.parametrize('prefix', ['', 'robot1/'])
def test_frame_prefix_reaches_the_frame_id(prefix):
    assert _frame_id(_nodes(frame_prefix=prefix)[0]) == f'{prefix}laser_frame'


def test_config_matches_the_node_name_and_the_urdf_frame():
    config = yaml.safe_load((SOURCE / 'config/laser.yaml').read_text())
    parameters = config['/**/laser_node']['ros__parameters']
    assert parameters['frame_id'] == 'laser_frame'
    assert parameters['product_name'] == 'LDLiDAR_LD19'
    assert parameters['port_name'] == '/dev/ttyACM0'
    assert parameters['serial_baudrate'] == 230400
    assert parameters['laser_scan_topic_name'] == 'scan'
