"""hardware.yaml, its loader, its documentation and the files that read it agree."""
import re
from pathlib import Path

import yaml
from beast_mujoco.hardware_config import HARDWARE_DEFAULTS

SOURCE = Path(__file__).resolve().parents[1]
ROOT = SOURCE.parent


def test_shipped_profile_lists_every_key():
    assert set(yaml.safe_load((SOURCE / 'config/hardware.yaml').read_text())) == set(HARDWARE_DEFAULTS)


def test_every_key_is_commented():
    lines = [line for line in (SOURCE / 'config/hardware.yaml').read_text().splitlines()
             if re.match(r'\w+:', line)]
    assert len(lines) == len(HARDWARE_DEFAULTS) and all('#' in line for line in lines)


def test_shipped_values_are_the_documented_defaults():
    assert yaml.safe_load((SOURCE / 'config/hardware.yaml').read_text()) == HARDWARE_DEFAULTS


def test_readmes_document_every_key():
    for readme in (ROOT / 'README.md', SOURCE / 'README.md'):
        text = readme.read_text()
        for key in HARDWARE_DEFAULTS:
            assert f'`{key}`' in text, f'{key} missing from {readme}'


def test_urdf_reads_the_same_keys():
    common = (ROOT / 'beast_description/urdf/base.common.xacro').read_text()
    for key in HARDWARE_DEFAULTS:
        assert f"hardware.get('{key}'" in common


def test_launch_files_read_the_profile_through_the_shared_loader():
    for launch in (SOURCE / 'launch/beast.launch.py', ROOT / 'beast_control/launch/control.launch.py'):
        assert 'load_hardware_config' in launch.read_text()
