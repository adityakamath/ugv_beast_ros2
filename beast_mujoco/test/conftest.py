"""Shared fixtures: models built from the shipped description with absolute mesh paths."""
import os
from pathlib import Path

os.environ.setdefault('MUJOCO_GL', 'egl')   # before mujoco loads
import mujoco  # noqa: E402
import pytest
import yaml

from beast_mujoco.build_mujoco_models import build

ROOT = Path(__file__).resolve().parents[2]
HARDWARE = ROOT / 'beast_bringup' / 'config' / 'hardware.yaml'


@pytest.fixture(scope='session')
def build_model(tmp_path_factory):
    """Compile the model for a hardware profile (a dict of overrides) and scene."""
    cache = {}

    def make(overrides=None, scene='flat'):
        key = (tuple(sorted((overrides or {}).items())), str(scene))
        if key not in cache:
            directory = tmp_path_factory.mktemp('model')
            profile = {**yaml.safe_load(HARDWARE.read_text()), **(overrides or {})}
            hardware = directory / 'hardware.yaml'
            hardware.write_text(yaml.safe_dump(profile))
            output = build(directory / 'beast_base.xml', absolute=True, scene=scene,
                           description_dir=ROOT / 'beast_description', hardware_config=hardware)
            cache[key] = mujoco.MjModel.from_xml_path(str(output))
        return cache[key]

    return make
