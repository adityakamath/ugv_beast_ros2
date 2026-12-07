#!/usr/bin/env python3
"""
Tests for beast_description URDF/Xacro files.

Tests that the xacro parses to valid XML for every hardware profile and that the
pre-built URDFs match it, so no physical device is required.
"""

import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest
import yaml

_PKG_SRC = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
_URDF_BASE = os.path.join(_PKG_SRC, 'urdf', 'base.urdf.xacro')
_HARDWARE = os.path.join(_PKG_SRC, '..', 'beast_bringup', 'config', 'hardware.yaml')

# Pre-built URDF -> hardware profile it is generated from
_PREBUILT = {
    'base.urdf': {'lidar': False, 'camera': False},
    'base_lidar_camera.urdf': {'lidar': True, 'camera': True},
}

_WHEEL_JOINTS = {'left_up_wheel_joint', 'left_down_wheel_joint',
                 'right_up_wheel_joint', 'right_down_wheel_joint'}
_LIDAR_LINKS = {'laser_link', 'laser_frame'}
_CAMERA_LINKS = {'front_camera_link', 'front_camera_optical_frame'}
_CAMERA_3D_LINKS = {'3d_camera_link'}
_PAN_TILT_LINKS = {'pt_base_link', 'pt_link1', 'pt_link2', 'pt_camera_link'}


def _portable(xml):
    """The pre-built URDFs point at the local meshes by relative path."""
    return xml.replace('package://beast_description/meshes/', '../meshes/')


def _xacro(hardware_config):
    """Run xacro and return (stdout, stderr, returncode)."""
    result = subprocess.run(
        ['xacro', _URDF_BASE, f'hardware_config:={hardware_config}'],
        capture_output=True, text=True, timeout=30,
    )
    return result.stdout, result.stderr, result.returncode


def _xacro_profile(profile, tmp_path):
    """Run xacro on a hardware profile written to a temporary file."""
    config = tmp_path / 'hardware.yaml'
    config.write_text(yaml.safe_dump(profile))
    return _xacro(config)


def _links(xml):
    return {link.get('name') for link in ET.fromstring(xml).findall('link')}


def _strip_comments(xml):
    return re.sub(r'<!--.*?-->', '', xml, flags=re.S).strip()


# ── base URDF ────────────────────────────────────────────────────────────────

def test_robot_structure():
    stdout, stderr, rc = _xacro(_HARDWARE)
    assert rc == 0, stderr
    root = ET.fromstring(stdout)
    assert root.tag == 'robot'
    assert {'base_link', 'base_footprint', 'base_imu_link', 'rpi5_link'} <= _links(stdout)
    joints = {joint.get('name') for joint in root.findall('joint')}
    assert _WHEEL_JOINTS <= joints


def test_hardware_config_is_required():
    result = subprocess.run(['xacro', _URDF_BASE], capture_output=True, text=True, timeout=30)
    assert result.returncode != 0


def test_wheels_roll_about_minus_y():
    stdout, _, rc = _xacro(_HARDWARE)
    assert rc == 0
    for joint in ET.fromstring(stdout).findall('joint'):
        if joint.get('name') in _WHEEL_JOINTS:
            assert joint.find('axis').get('xyz') == '0 -1 0'


# ── hardware profile ─────────────────────────────────────────────────────────

@pytest.mark.parametrize('settings,present,absent', [
    ({'lidar': False, 'camera': False}, {'base_link', 'rpi5_link'},
     _LIDAR_LINKS | _CAMERA_LINKS | _CAMERA_3D_LINKS | _PAN_TILT_LINKS),
    ({'lidar': True, 'camera': False}, _LIDAR_LINKS, _CAMERA_LINKS),
    ({'lidar': False, 'camera': True}, _CAMERA_LINKS, _LIDAR_LINKS),
    ({'lidar': True, 'camera': True}, _LIDAR_LINKS | _CAMERA_LINKS, set()),
    ({'lidar': False, 'camera': False, 'camera_3d': True}, _CAMERA_3D_LINKS,
     _CAMERA_LINKS | _PAN_TILT_LINKS),
    ({'lidar': False, 'camera': False, 'pan_tilt': True}, _PAN_TILT_LINKS,
     _CAMERA_LINKS | _CAMERA_3D_LINKS),
    ({'lidar': False, 'camera': False, 'imu': False}, {'base_link'}, {'base_imu_link'}),
    ({'lidar': False, 'camera': False, 'rpi5': False}, {'base_link'}, {'rpi5_link'}),
])
def test_hardware_presence_removes_complete_assemblies(settings, present, absent, tmp_path):
    stdout, stderr, rc = _xacro_profile(settings, tmp_path)
    assert rc == 0, stderr
    links = _links(stdout)
    assert present <= links
    assert not absent & links


def test_missing_keys_use_defaults(tmp_path):
    stdout, stderr, rc = _xacro_profile({}, tmp_path)
    assert rc == 0, stderr
    links = _links(stdout)
    assert (_LIDAR_LINKS | _CAMERA_LINKS | {'base_imu_link', 'rpi5_link'}) <= links
    assert not (_CAMERA_3D_LINKS | _PAN_TILT_LINKS) & links


@pytest.mark.parametrize('settings', [
    {'camera': True, 'camera_3d': True},
    {'camera': True, 'pan_tilt': True},
])
def test_conflicting_hardware_fails(settings, tmp_path):
    _, _, rc = _xacro_profile(settings, tmp_path)
    assert rc != 0


def test_shipped_profile_is_valid():
    with open(_HARDWARE) as f:
        profile = yaml.safe_load(f)
    assert set(profile) == {'lidar', 'camera', 'camera_3d', 'pan_tilt', 'imu', 'rpi5'}
    assert all(isinstance(value, bool) for value in profile.values())


# ── pan-tilt ─────────────────────────────────────────────────────────────────

def test_pan_tilt_joints_and_limits(tmp_path):
    stdout, stderr, rc = _xacro_profile(
        {'lidar': False, 'camera': False, 'pan_tilt': True}, tmp_path)
    assert rc == 0, stderr
    joints = {j.get('name'): j for j in ET.fromstring(stdout).findall('joint')}
    pan = joints['pt_base_link_to_pt_link1']
    tilt = joints['pt_link1_to_pt_link2']
    assert pan.get('type') == tilt.get('type') == 'revolute'
    assert float(pan.find('limit').get('upper')) == pytest.approx(3.14)
    assert float(tilt.find('limit').get('lower')) == pytest.approx(-0.5233333)
    assert float(tilt.find('limit').get('upper')) == pytest.approx(1.5707963)


# ── meshes ───────────────────────────────────────────────────────────────────

def test_meshes_exist(tmp_path):
    stdout, _, rc = _xacro_profile(
        {'lidar': True, 'camera': False, 'pan_tilt': True, 'camera_3d': False}, tmp_path)
    assert rc == 0
    names = set(re.findall(r'package://beast_description/meshes/([\w.]+)', stdout))
    assert {'beast_base.stl', 'ld06_lidar.stl', 'pt_link2.stl', 'rpi5.stl'} <= names
    for name in names:
        assert os.path.isfile(os.path.join(_PKG_SRC, 'meshes', name)), name


# ── pre-built URDFs ──────────────────────────────────────────────────────────

class TestPrebuiltUrdf:
    """The pre-built URDFs match the xacro and load their meshes by relative path."""

    @pytest.mark.parametrize('name', sorted(_PREBUILT))
    def test_not_stale(self, name, tmp_path):
        stdout, stderr, rc = _xacro_profile(_PREBUILT[name], tmp_path)
        assert rc == 0, stderr
        with open(os.path.join(_PKG_SRC, 'urdf', name)) as f:
            existing = f.read()
        assert _strip_comments(_portable(stdout)) == _strip_comments(existing), \
            f'{name} is stale: regenerate with python3 test/test_urdf_xacro.py --write'

    @pytest.mark.parametrize('name', sorted(_PREBUILT))
    def test_uses_relative_meshes(self, name):
        with open(os.path.join(_PKG_SRC, 'urdf', name)) as f:
            xml = f.read()
        assert 'package://' not in xml
        for rel in re.findall(r'filename="([^"]+)"', xml):
            assert os.path.isfile(os.path.join(_PKG_SRC, 'urdf', rel)), rel

    def test_base_has_no_optional_sensors(self):
        with open(os.path.join(_PKG_SRC, 'urdf', 'base.urdf')) as f:
            links = _links(f.read())
        assert not (_LIDAR_LINKS | _CAMERA_LINKS) & links

    def test_lidar_camera_urdf_has_both(self):
        with open(os.path.join(_PKG_SRC, 'urdf', 'base_lidar_camera.urdf')) as f:
            links = _links(f.read())
        assert (_LIDAR_LINKS | _CAMERA_LINKS) <= links


if __name__ == '__main__' and '--write' in sys.argv:
    import tempfile
    for out_name, profile in _PREBUILT.items():
        with tempfile.TemporaryDirectory() as tmp:
            config = os.path.join(tmp, 'hardware.yaml')
            with open(config, 'w') as f:
                yaml.safe_dump(profile, f)
            out, err, code = _xacro(config)
        if code != 0:
            sys.exit(err)
        with open(os.path.join(_PKG_SRC, 'urdf', out_name), 'w') as out_file:
            out_file.write(_portable(out))
        print(f'wrote urdf/{out_name}')
