#!/usr/bin/env python3
"""
Smoke tests for beast_bringup launch argument surfaces.

CLI smoke checks cover argument declarations; validation and hardware routing
are inspected directly through launch setup functions.

These tests do NOT start any nodes - they only validate the launch surface.
"""

import re
import subprocess

import pytest


def _show_arguments(package, launch_file, extra_args=None):
    """Run `ros2 launch --show-arguments` and return stdout + returncode."""
    cmd = ['ros2', 'launch', '--show-arguments', package, launch_file]
    if extra_args:
        cmd += extra_args
    result = subprocess.run(cmd, capture_output=True, text=True, timeout=30)
    return result.stdout + result.stderr, result.returncode


def _unwrapped(actions):
    """The robot's actions without the namespace group beast.launch.py wraps them in."""
    from launch.actions import GroupAction
    if len(actions) != 1 or not isinstance(actions[0], GroupAction):
        return actions
    return [a for a in actions[0].get_sub_entities()
            if not type(a).__name__.startswith(('Push', 'Pop', 'SetLaunchConfiguration'))]


def _validate_setup(package, filename, overrides):
    """Call validation directly; ros2 launch --noninteractive is not a dry-run."""
    import importlib.util
    from pathlib import Path
    from launch import LaunchContext
    from launch.actions import DeclareLaunchArgument

    path = Path(__file__).resolve().parents[2] / package / 'launch' / filename
    spec = importlib.util.spec_from_file_location(package + filename, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    context = LaunchContext()
    for action in module.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    context.launch_configurations.update(overrides)
    return _unwrapped(module.launch_setup(context))


# ── beast.launch.py argument surface ─────────────────────────────────────────

class TestBeastBringupArgs:
    """Checks that the top-level launch declares all expected arguments."""

    EXPECTED_ARGS = ['namespace', 'hardware_config', 'fusion_mode', 'diagnostics', 'mission', 'map_name',
                     'wp_loops', 'use_composition', 'use_sim_time', 'sim', 'scene']

    def test_all_expected_arguments_declared(self):
        out, rc = _show_arguments('beast_bringup', 'beast.launch.py')
        assert rc == 0, out
        for arg in self.EXPECTED_ARGS:
            assert f"'{arg}'" in out, f'{arg} is not declared'


# ── hardware profile validation ──────────────────────────────────────────────

class TestHardwareProfile:
    """beast.launch.py rejects bad hardware profiles before anything starts."""

    def _setup(self, tmp_path, content, **overrides):
        config = tmp_path / 'hardware.yaml'
        config.write_text(content)
        return _validate_setup('beast_bringup', 'beast.launch.py',
                               {'hardware_config': str(config), 'namespace': '', **overrides})

    @staticmethod
    def _launches(actions):
        return [re.search(r"'([\w.]+\.launch\.py)'", str(a.launch_description_source.location)).group(1)
                for a in actions if type(a).__name__ == 'IncludeLaunchDescription']

    def test_valid_profile_includes_control_and_laser(self, tmp_path):
        actions = self._setup(tmp_path, 'lidar: true\ncamera: false\n')
        assert self._launches(actions) == ['control.launch.py', 'navigation.launch.py', 'laser.launch.py']

    def test_sim_skips_the_laser_driver(self, tmp_path):
        actions = self._setup(tmp_path, 'lidar: true\n', sim='true', mission='map')
        assert self._launches(actions) == ['control.launch.py', 'navigation.launch.py']

    def test_lidar_off_skips_the_laser(self, tmp_path):
        actions = self._setup(tmp_path, 'lidar: false\n')
        assert self._launches(actions) == ['control.launch.py', 'ekf.launch.py']

    def test_empty_profile_is_valid(self, tmp_path):
        assert self._setup(tmp_path, '')

    def test_unknown_key_is_rejected(self, tmp_path):
        with pytest.raises(ValueError, match='unknown hardware groups'):
            self._setup(tmp_path, 'lidar: true\nsonar: true\n')

    @pytest.mark.parametrize('value', ['"yes"', '1', 'null'])
    def test_non_boolean_value_is_rejected(self, tmp_path, value):
        with pytest.raises(ValueError, match='YAML boolean'):
            self._setup(tmp_path, f'lidar: {value}\n')

    def test_non_mapping_is_rejected(self, tmp_path):
        with pytest.raises(ValueError, match='must be a mapping'):
            self._setup(tmp_path, '- lidar\n- camera\n')

    @pytest.mark.parametrize('content', ['camera: true\ncamera_3d: true\n', 'camera: true\npan_tilt: true\n'])
    def test_conflicting_front_mounts_are_rejected(self, tmp_path, content):
        with pytest.raises(ValueError, match='cannot both be true'):
            self._setup(tmp_path, content)

    def test_imu_off_needs_the_odom_fusion_mode(self, tmp_path):
        with pytest.raises(RuntimeError, match='fusion_mode:=odom'):
            self._setup(tmp_path, 'imu: false\n')
        assert self._setup(tmp_path, 'imu: false\n', fusion_mode='odom')

    def test_unknown_fusion_mode_is_rejected(self, tmp_path):
        with pytest.raises(RuntimeError, match='Unknown fusion_mode'):
            self._setup(tmp_path, '', fusion_mode='magic')

    def test_diagnostics_adds_the_aggregator(self, tmp_path):
        names = [getattr(a, 'node_executable', None) for a in self._setup(tmp_path, '')]
        assert 'aggregator_node' in names
        names = [getattr(a, 'node_executable', None) for a in self._setup(tmp_path, '', diagnostics='false')]
        assert 'aggregator_node' not in names

    def test_diagnostics_must_be_boolean(self, tmp_path):
        with pytest.raises(RuntimeError, match='true/false'):
            self._setup(tmp_path, '', diagnostics='sometimes')

    def test_control_does_not_publish_odom_tf(self, tmp_path):
        control = self._setup(tmp_path, '')[0]
        assert dict(control.launch_arguments)['enable_odom_tf'] == 'false'

    def test_shipped_profile_is_accepted(self):
        from pathlib import Path
        shipped = Path(__file__).resolve().parents[1] / 'config' / 'hardware.yaml'
        actions = _validate_setup('beast_bringup', 'beast.launch.py',
                                  {'hardware_config': str(shipped), 'namespace': ''})
        assert actions


# ── namespace ────────────────────────────────────────────────────────────────

class TestNamespace:
    """The namespace becomes the TF frame prefix and must be a valid ROS name."""

    def _include_args(self, namespace):
        from pathlib import Path
        shipped = Path(__file__).resolve().parents[1] / 'config' / 'hardware.yaml'
        actions = _validate_setup('beast_bringup', 'beast.launch.py',
                                  {'hardware_config': str(shipped), 'namespace': namespace})
        return dict(actions[0].launch_arguments)

    def test_no_namespace_means_no_frame_prefix(self):
        assert self._include_args('')['frame_prefix'] == ''

    def test_namespace_becomes_frame_prefix(self):
        assert self._include_args('robot1')['frame_prefix'] == 'robot1/'

    def test_nested_namespace_becomes_frame_prefix(self):
        assert self._include_args('fleet/robot1')['frame_prefix'] == 'fleet/robot1/'

    @pytest.mark.parametrize('namespace', ['1robot', 'robot 1', 'robot-1', 'a//b'])
    def test_invalid_namespace_is_rejected(self, namespace):
        with pytest.raises(RuntimeError, match='valid ROS name'):
            self._include_args(namespace)
