"""The EKF configs and launch: fusion modes, inputs that match esp32_node, and frame wiring."""
import importlib.util
from pathlib import Path

import pytest
import yaml
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument

SOURCE = Path(__file__).resolve().parents[1]
CONFIGS = SOURCE / 'config' / 'robot_localization'
STATE = ['x', 'y', 'z', 'roll', 'pitch', 'yaw', 'vx', 'vy', 'vz', 'vroll', 'vpitch', 'vyaw', 'ax', 'ay', 'az']


def _module():
    spec = importlib.util.spec_from_file_location('ekf_launch', SOURCE / 'launch/ekf.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _parameters(name):
    return yaml.safe_load((CONFIGS / name).read_text())['/**/ekf_node']['ros__parameters']


def _fused(parameters, sensor):
    return {state for state, used in zip(STATE, parameters[f'{sensor}_config']) if used}


def _setup(**arguments):
    module = _module()
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(arguments)
    return module.launch_setup(context)


@pytest.mark.parametrize('mode, name', [('base', 'ekf.yaml'), ('odom', 'ekf_odom.yaml')])
def test_fusion_mode_selects_the_config(mode, name):
    assert _module().ekf_config(mode) == name
    assert (CONFIGS / name).is_file()


@pytest.mark.parametrize('mode', ['imu', '', 'Base'])
def test_unknown_fusion_mode_is_rejected(mode):
    with pytest.raises(RuntimeError, match='Unknown fusion_mode'):
        _module().ekf_config(mode)


@pytest.mark.parametrize('name', ['ekf.yaml', 'ekf_odom.yaml'])
def test_common_settings(name):
    parameters = _parameters(name)
    assert parameters['two_d_mode'] is True and parameters['publish_tf'] is True
    assert (parameters['odom_frame'], parameters['base_link_frame']) == ('odom', 'base_footprint')
    assert len(parameters['process_noise_covariance']) == 225


def test_base_fuses_velocities_and_the_gyro():
    parameters = _parameters('ekf.yaml')
    assert (parameters['odom0'], parameters['imu0']) == ('odom', 'imu/data')
    assert _fused(parameters, 'odom0') == {'vx', 'vyaw'}
    assert _fused(parameters, 'imu0') == {'vyaw'}


def test_odom_mode_has_no_imu():
    parameters = _parameters('ekf_odom.yaml')
    assert 'imu0' not in parameters
    assert _fused(parameters, 'odom0') == {'x', 'y', 'yaw', 'vx', 'vyaw'}


def test_inputs_are_what_esp32_node_publishes():
    source = (SOURCE.parent / 'beast_control/beast_control/esp32_node.py').read_text()
    for topic in (_parameters('ekf.yaml')['odom0'], 'imu/data_raw'):
        assert f"'{topic}'" in source
    filtered = (SOURCE / 'beast_navigation/gyro_bias_node.py').read_text()
    assert f"'{_parameters('ekf.yaml')['imu0']}'" in filtered and "'imu/data_raw'" in filtered


@pytest.mark.parametrize('prefix', ['', 'robot1/'])
def test_frame_prefix_reaches_the_ekf(prefix):
    node, *_ = _setup(frame_prefix=prefix)
    overrides = {}
    for params in node._Node__parameters:
        if isinstance(params, dict):
            overrides.update({''.join(k_.text for k_ in k):
                              v if isinstance(v, (bool, int, float)) else yaml.safe_load(''.join(v_.text for v_ in v))
                              for k, v in params.items()})
    assert overrides['odom_frame'] == f'{prefix}odom'
    assert overrides['base_link_frame'] == f'{prefix}base_footprint'
    assert overrides['world_frame'] == f'{prefix}odom'


def test_sim_time_must_be_boolean():
    with pytest.raises(RuntimeError, match='true/false'):
        _setup(use_sim_time='maybe')
