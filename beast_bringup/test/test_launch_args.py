#!/usr/bin/env python3
"""
Smoke tests for beast_bringup launch argument surfaces.

CLI smoke checks cover argument declarations; validation and hardware routing
are inspected directly through launch setup functions.

These tests do NOT start any nodes - they only validate the launch surface.
"""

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

    EXPECTED_ARGS = ['namespace', 'hardware_config']

    def test_all_expected_arguments_declared(self):
        out, rc = _show_arguments('beast_bringup', 'beast.launch.py')
        assert rc == 0, out
        for arg in self.EXPECTED_ARGS:
            assert f"'{arg}'" in out, f'{arg} is not declared'


# ── hardware profile validation ──────────────────────────────────────────────

class TestHardwareProfile:
    """beast.launch.py rejects bad hardware profiles before anything starts."""

    def _setup(self, tmp_path, content):
        config = tmp_path / 'hardware.yaml'
        config.write_text(content)
        return _validate_setup('beast_bringup', 'beast.launch.py',
                               {'hardware_config': str(config), 'namespace': ''})

    def test_valid_profile_includes_control(self, tmp_path):
        actions = self._setup(tmp_path, 'lidar: true\ncamera: false\n')
        assert len(actions) == 1
        assert type(actions[0]).__name__ == 'IncludeLaunchDescription'

    def test_empty_profile_is_valid(self, tmp_path):
        assert self._setup(tmp_path, '')

    def test_unknown_key_is_rejected(self, tmp_path):
        with pytest.raises(RuntimeError, match='Unknown hardware keys'):
            self._setup(tmp_path, 'lidar: true\nsonar: true\n')

    @pytest.mark.parametrize('value', ['"yes"', '1', 'null'])
    def test_non_boolean_value_is_rejected(self, tmp_path, value):
        with pytest.raises(RuntimeError, match='must be true or false'):
            self._setup(tmp_path, f'lidar: {value}\n')

    def test_non_mapping_is_rejected(self, tmp_path):
        with pytest.raises(RuntimeError, match='must be a YAML mapping'):
            self._setup(tmp_path, '- lidar\n- camera\n')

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
