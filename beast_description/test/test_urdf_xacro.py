#!/usr/bin/env python3
"""
Tests for beast_description URDF/Xacro files.

Checks that the xacro expands for every sensor combination and that the
pre-built URDFs match it.
"""

import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

import pytest

_PKG_SRC = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
_URDF_BASE = os.path.join(_PKG_SRC, 'urdf', 'base.urdf.xacro')

# Pre-built URDF -> xacro arguments
_PREBUILT = {
    'base.urdf': [],
    'base_lidar_camera.urdf': ['lidar:=true', 'camera:=true'],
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


def _xacro(args):
    """Run xacro and return (stdout, stderr, returncode)."""
    result = subprocess.run(
        ['xacro', _URDF_BASE] + args,
        capture_output=True, text=True, timeout=30,
    )
    return result.stdout, result.stderr, result.returncode


def _links(xml):
    return {link.get('name') for link in ET.fromstring(xml).findall('link')}


def _strip_comments(xml):
    return re.sub(r'<!--.*?-->', '', xml, flags=re.S).strip()


# ── structure ────────────────────────────────────────────────────────────────

def test_base_has_no_optional_sensors():
    stdout, stderr, rc = _xacro([])
    assert rc == 0, stderr
    links = _links(stdout)
    assert {'base_footprint', 'base_link', 'rpi5_link', 'base_imu_link'} <= links
    assert not (_LIDAR_LINKS | _CAMERA_LINKS) & links
    joints = {j.get('name') for j in ET.fromstring(stdout).findall('joint')}
    assert _WHEEL_JOINTS <= joints


@pytest.mark.parametrize('args,present,absent', [
    (['lidar:=true'], _LIDAR_LINKS, _CAMERA_LINKS),
    (['camera:=true'], _CAMERA_LINKS, _LIDAR_LINKS),
    (['lidar:=true', 'camera:=true'], _LIDAR_LINKS | _CAMERA_LINKS, set()),
    (['camera_3d:=true'], _CAMERA_3D_LINKS, _CAMERA_LINKS | _PAN_TILT_LINKS),
    (['pan_tilt:=true'], _PAN_TILT_LINKS, _CAMERA_LINKS | _CAMERA_3D_LINKS),
])
def test_optional_sensors(args, present, absent):
    stdout, stderr, rc = _xacro(args)
    assert rc == 0, stderr
    links = _links(stdout)
    assert present <= links
    assert not absent & links


def test_pan_tilt_joints_and_limits():
    stdout, stderr, rc = _xacro(['pan_tilt:=true'])
    assert rc == 0, stderr
    joints = {j.get('name'): j for j in ET.fromstring(stdout).findall('joint')}
    pan = joints['pt_base_link_to_pt_link1']
    tilt = joints['pt_link1_to_pt_link2']
    assert pan.get('type') == tilt.get('type') == 'revolute'
    assert float(pan.find('limit').get('upper')) == pytest.approx(3.14)
    assert float(tilt.find('limit').get('lower')) == pytest.approx(-0.5233333)
    assert float(tilt.find('limit').get('upper')) == pytest.approx(1.5707963)


@pytest.mark.parametrize('args', [
    ['camera:=true', 'camera_3d:=true'],
    ['camera:=true', 'pan_tilt:=true'],
])
def test_conflicting_options_fail(args):
    _, _, rc = _xacro(args)
    assert rc != 0


def test_meshes_exist():
    stdout, _, rc = _xacro(['lidar:=true', 'camera:=true'])
    assert rc == 0
    for name in re.findall(r'package://beast_description/meshes/([\w.]+)', stdout):
        assert os.path.isfile(os.path.join(_PKG_SRC, 'meshes', name)), name


# ── pre-built URDFs ──────────────────────────────────────────────────────────

@pytest.mark.parametrize('name,args', sorted(_PREBUILT.items()))
def test_prebuilt_urdf_not_stale(name, args):
    stdout, stderr, rc = _xacro(args)
    assert rc == 0, stderr
    with open(os.path.join(_PKG_SRC, 'urdf', name)) as f:
        existing = f.read()
    assert _strip_comments(_portable(stdout)) == _strip_comments(existing), \
        f'{name} is stale: regenerate with python3 test/test_urdf_xacro.py --write'


@pytest.mark.parametrize('name', sorted(_PREBUILT))
def test_prebuilt_urdf_uses_relative_meshes(name):
    with open(os.path.join(_PKG_SRC, 'urdf', name)) as f:
        xml = f.read()
    assert 'package://' not in xml
    for rel in re.findall(r'filename="([^"]+)"', xml):
        assert os.path.isfile(os.path.join(_PKG_SRC, 'urdf', rel)), rel


if __name__ == '__main__' and '--write' in sys.argv:
    for out_name, out_args in _PREBUILT.items():
        out, err, code = _xacro(out_args)
        if code != 0:
            sys.exit(err)
        with open(os.path.join(_PKG_SRC, 'urdf', out_name), 'w') as out_file:
            out_file.write(_portable(out))
        print(f'wrote urdf/{out_name}')
