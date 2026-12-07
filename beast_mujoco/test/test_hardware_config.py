"""The hardware profile loader shared by bringup, control and model generation."""
import pytest
import yaml

from beast_mujoco.hardware_config import HARDWARE_DEFAULTS, load_hardware_config
from conftest import HARDWARE


def _write(tmp_path, text):
    path = tmp_path / 'hardware.yaml'
    path.write_text(text)
    return path


def test_shipped_profile_is_valid():
    assert set(load_hardware_config(HARDWARE)) == set(HARDWARE_DEFAULTS)


def test_default_path_is_the_bringup_profile():
    assert load_hardware_config() == load_hardware_config(HARDWARE)


def test_missing_keys_use_the_defaults(tmp_path):
    assert load_hardware_config(_write(tmp_path, 'lidar: false\n')) == {**HARDWARE_DEFAULTS, 'lidar': False}


def test_empty_file_uses_the_defaults(tmp_path):
    assert load_hardware_config(_write(tmp_path, '')) == HARDWARE_DEFAULTS


@pytest.mark.parametrize('text, message', [
    ('lasers: true\n', 'unknown hardware groups'),
    ('lidar: yes please\n', 'YAML boolean'),
    ('lidar: 1\n', 'YAML boolean'),
    ('[lidar]\n', 'must be a mapping'),
    ('camera: true\ncamera_3d: true\n', 'cannot both be true'),
    ('camera: true\npan_tilt: true\n', 'cannot both be true'),
])
def test_invalid_profiles_are_rejected(tmp_path, text, message):
    with pytest.raises(ValueError, match=message):
        load_hardware_config(_write(tmp_path, text))


def test_defaults_match_the_description():
    """The description's xacro defaults are the loader's defaults."""
    from conftest import ROOT
    common = (ROOT / 'beast_description/urdf/base.common.xacro').read_text()
    for name, default in HARDWARE_DEFAULTS.items():
        assert f"hardware.get('{name}', {default})" in common, name
    assert yaml.safe_load(HARDWARE.read_text())
