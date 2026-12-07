"""Shared optional-hardware configuration for bringup, control and model generation."""
from pathlib import Path

import yaml

from beast_mujoco.paths import package_share

HARDWARE_DEFAULTS = {'lidar': True, 'camera': True, 'camera_3d': False, 'pan_tilt': False,
                     'imu': True, 'rpi5': True}
# The camera shares the front mounting points with the 3D camera box and the pan-tilt.
CONFLICTS = (('camera', 'camera_3d'), ('camera', 'pan_tilt'))


def load_hardware_config(path=None):
    path = Path(path) if path else package_share('beast_bringup') / 'config/hardware.yaml'
    with path.open() as stream:
        settings = yaml.safe_load(stream) or {}
    if not isinstance(settings, dict):
        raise ValueError(f'{path}: hardware configuration must be a mapping')
    unknown = set(settings) - set(HARDWARE_DEFAULTS)
    if unknown:
        raise ValueError(f'{path}: unknown hardware groups: {sorted(unknown)}')
    settings = {**HARDWARE_DEFAULTS, **settings}
    for name, enabled in settings.items():
        if not isinstance(enabled, bool):
            raise ValueError(f'{path}: {name} must be a YAML boolean (true or false)')
    for first, second in CONFLICTS:
        if settings[first] and settings[second]:
            raise ValueError(f'{path}: {first} and {second} cannot both be true')
    return settings
