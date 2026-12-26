#!/usr/bin/env python3
"""Generate the configured Beast MJCF from the URDF and the simulation settings.

Run python3 -m beast_mujoco.build_mujoco_models to regenerate the base model.
--absolute keeps mesh paths valid when a launch file generates a temporary model.
"""
import argparse
from contextlib import contextmanager
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
import xacro
import xacro.substitution_args
import yaml

from beast_mujoco.hardware_config import load_hardware_config
from beast_mujoco.paths import package_share

SIM_PACKAGE = package_share('beast_mujoco')


def settings():
    return yaml.safe_load((SIM_PACKAGE / 'config/mujoco.yaml').read_text())


@contextmanager
def package_paths(packages):
    """Resolve $(find ...) without requiring a ROS Python installation."""
    original = xacro.substitution_args._eval_find
    xacro.substitution_args._eval_find = lambda name: str(packages[name]) if name in packages else original(name)
    try:
        yield
    finally:
        xacro.substitution_args._eval_find = original


def expand_urdf(description, hardware_config=None):
    """The robot URDF for the hardware profile."""
    hardware_config = hardware_config or package_share('beast_bringup') / 'config/hardware.yaml'
    load_hardware_config(hardware_config)  # Validate Python API callers as well as CLI profiles.
    with package_paths({'beast_description': description}):
        doc = xacro.process_file(str(description / 'urdf/base.urdf.xacro'),
                                 mappings={'hardware_config': str(Path(hardware_config).resolve())})
    return ET.fromstring(doc.toxml())


def _vector(text, default='0 0 0'):
    return np.array([float(value) for value in (text or default).split()])


def _transform(origin):
    """4x4 matrix of a URDF origin (fixed-axis rpy)."""
    matrix = np.eye(4)
    if origin is not None:
        matrix[:3, :3] = Rotation.from_euler('xyz', _vector(origin.get('rpy'))).as_matrix()
        matrix[:3, 3] = _vector(origin.get('xyz'))
    return matrix


def link_poses(urdf):
    """Pose of every link in base_link, following the joints at their zero position."""
    children = {}
    for joint in urdf.findall('joint'):
        children.setdefault(joint.find('parent').get('link'), []).append(joint)
    poses = {'base_link': np.eye(4)}
    pending = ['base_link']
    while pending:
        parent = pending.pop()
        for joint in children.get(parent, []):
            child = joint.find('child').get('link')
            poses[child] = poses[parent] @ _transform(joint.find('origin'))
            pending.append(child)
    return poses


def _quat(matrix):
    x, y, z, w = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    return [w, x, y, z]


def add_visuals(spec, body, urdf, description):
    """Every mesh of the URDF below base_link, as non-colliding geoms with the URDF masses."""
    poses = link_poses(urdf)
    colors = {m.get('name'): [float(v) for v in m.find('color').get('rgba').split()]
              for m in urdf.findall('material') if m.find('color') is not None}
    added = set()
    for link in urdf.findall('link'):
        name = link.get('name')
        if name not in poses:
            continue
        mass = link.find('inertial/mass')
        meshes = [v for v in link.findall('visual') if v.find('geometry/mesh') is not None]
        for index, visual in enumerate(meshes):
            filename = visual.find('geometry/mesh').get('filename')
            mesh = Path(filename).stem
            if mesh not in added:
                spec.add_mesh(name=mesh, file=str((description / 'meshes' / Path(filename).name).resolve()))
                added.add(mesh)
            pose = poses[name] @ _transform(visual.find('origin'))
            material = visual.find('material')
            kwargs = {}
            if mass is not None and index == 0:
                kwargs['mass'] = float(mass.get('value'))
            body.add_geom(name=f'{name}_visual', type=mujoco.mjtGeom.mjGEOM_MESH, meshname=mesh,
                          pos=pose[:3, 3], quat=_quat(pose), contype=0, conaffinity=0, group=1,
                          rgba=colors.get(material.get('name') if material is not None else None,
                                          [0.6, 0.6, 0.6, 1.0]), **kwargs)
    return poses


CAMERA_FOVY = 100.0   # degrees; the 160-degree lens of the real camera is wider than a pinhole model can be


def add_sensors(spec, body, poses, config, lidar):
    """The IMU, the front camera and the LiDAR's rangefinder ring, at their URDF frames."""
    if 'base_imu_link' in poses:
        pose = poses['base_imu_link']
        body.add_site(name='base_imu_link', pos=pose[:3, 3], quat=_quat(pose), size=[0.003] * 3)
        spec.add_sensor(name='imu-accel', type=mujoco.mjtSensor.mjSENS_ACCELEROMETER,
                        objtype=mujoco.mjtObj.mjOBJ_SITE, objname='base_imu_link')
        spec.add_sensor(name='imu-gyro', type=mujoco.mjtSensor.mjSENS_GYRO,
                        objtype=mujoco.mjtObj.mjOBJ_SITE, objname='base_imu_link')
    if 'front_camera_optical_frame' in poses:
        # The URDF optical frame looks along +z with y down; a MuJoCo camera looks along -z with y up
        pose = poses['front_camera_optical_frame'] @ np.diag([1.0, -1.0, -1.0, 1.0])
        body.add_camera(name='front_camera', pos=pose[:3, 3], quat=_quat(pose), fovy=CAMERA_FOVY)
    if lidar and 'laser_frame' in poses:
        pose = poses['laser_frame']
        for degree in range(int(config['resolution'])):
            # A rangefinder looks along its site's +z: tilt it to +x, then turn it to the ray's angle
            ray = pose @ np.eye(4)
            ray[:3, :3] = pose[:3, :3] @ Rotation.from_euler(
                'ZY', [360.0 * degree / config['resolution'], 90.0], degrees=True).as_matrix()
            name = f'lidar-{degree}'
            body.add_site(name=name, pos=pose[:3, 3], quat=_quat(ray), size=[0.001] * 3)
            spec.add_sensor(name=name, type=mujoco.mjtSensor.mjSENS_RANGEFINDER,
                            objtype=mujoco.mjtObj.mjOBJ_SITE, objname=name,
                            cutoff=config['max_range'], intprm=[1, 0, 0])


def build_robot_spec(*, description_dir=None, hardware_config=None):
    """An editable spec of the robot with absolute mesh paths."""
    description = Path(description_dir).resolve() if description_dir else package_share('beast_description')
    urdf = expand_urdf(description, hardware_config)
    config = settings()
    drive, limits = config['drive'], config['command']['base_velocity']

    spec = mujoco.MjSpec()
    spec.modelname = 'beast'
    base_pose = _transform(urdf.find("joint[@name='beast_mount_joint']/origin"))
    # Planar drive: two slides and a yaw hinge, driven so the tracks cannot slip sideways
    slide_x = spec.worldbody.add_body(name='base_x', pos=base_pose[:3, 3], mass=1e-3, inertia=[1e-6] * 3,
                                      explicitinertial=True)
    slide_x.add_joint(name='x_joint', type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[1, 0, 0])
    slide_y = slide_x.add_body(name='base_y', mass=1e-3, inertia=[1e-6] * 3, explicitinertial=True)
    slide_y.add_joint(name='y_joint', type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 1, 0])
    body = slide_y.add_body(name='base_link')
    body.add_joint(name='yaw_joint', type=mujoco.mjtJoint.mjJNT_HINGE, axis=[0, 0, 1])
    poses = add_visuals(spec, body, urdf, description)

    # The chassis collides as a box that stands just clear of the floor
    body.add_geom(name='chassis_collision', type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.0055, 0.0, 0.041],
                  size=[0.1155, 0.098, 0.056], friction=config['chassis']['friction'], group=3,
                  rgba=[0, 0, 0, 0], mass=1e-3)
    for name, kind in (('x', 'translation'), ('y', 'translation'), ('yaw', 'yaw')):
        joint = f'{name}_joint'
        gain, limit = drive[kind]['velocity_gain'], drive[kind]['force_limit']
        spec.add_actuator(name=f'{name}_velocity', target=joint, trntype=mujoco.mjtTrn.mjTRN_JOINT,
                          gaintype=mujoco.mjtGain.mjGAIN_FIXED, biastype=mujoco.mjtBias.mjBIAS_AFFINE,
                          gainprm=[gain] + [0] * 9, biasprm=[0, 0, -gain] + [0] * 7,
                          forcelimited=mujoco.mjtLimited.mjLIMITED_TRUE, forcerange=[-limit, limit])
    add_sensors(spec, body, poses, config['lidar'], 'laser_frame' in poses)
    spec.add_numeric(name='base_velocity_limits', data=[limits[0], limits[1]])
    configure_physics(spec)
    return spec


def configure_physics(spec):
    physics = settings()['physics']
    spec.option.timestep = float(physics['timestep'])
    spec.option.iterations = int(physics['iterations'])
    spec.option.integrator = {'implicitfast': mujoco.mjtIntegrator.mjINT_IMPLICITFAST,
                              'implicit': mujoco.mjtIntegrator.mjINT_IMPLICIT,
                              'Euler': mujoco.mjtIntegrator.mjINT_EULER,
                              'RK4': mujoco.mjtIntegrator.mjINT_RK4}[physics['integrator']]


def resolve_assets(spec):
    """Resolve external scene assets before native attachment changes their context."""
    for assets, directory in ((spec.meshes, spec.meshdir), (spec.textures, spec.texturedir)):
        root = Path(spec.modelfiledir or '.') / directory
        for asset in assets:
            if asset.file:
                asset.file = str((root / asset.file).resolve())
    spec.meshdir = ''
    spec.texturedir = ''


def compose_scene(robot, scene='flat'):
    """The robot in a separate scene; scenes own the world geometry, visuals and lighting."""
    if scene is False or scene is None or scene == 'none':
        return robot
    if scene is True:
        scene = 'flat'
    bundled = SIM_PACKAGE / 'mjcf/scenes' / f'{scene}.xml'
    path = bundled if bundled.is_file() else Path(scene).expanduser().resolve()
    world = mujoco.MjSpec.from_file(str(path))
    resolve_assets(world)
    configure_physics(world)
    robot.default.name = 'beast_robot'
    world.attach(robot, prefix='', frame=world.worldbody.add_frame(name='beast_spawn'))
    return world


def build_spec(scene='flat', *, description_dir=None, hardware_config=None):
    return compose_scene(build_robot_spec(description_dir=description_dir,
                                          hardware_config=hardware_config), scene)


def build(output, absolute=False, scene=True, *, description_dir=None, hardware_config=None):
    output = Path(output).resolve()
    spec = build_spec(scene=scene, description_dir=description_dir, hardware_config=hardware_config)
    for mesh in [*spec.meshes, *spec.textures]:
        if mesh.file:
            path = Path(mesh.file).resolve()
            mesh.file = str(path) if absolute else os.path.relpath(path, output.parent).replace(os.sep, '/')
            # Let MuJoCo compile portable paths without changing process cwd.
            if not absolute:
                spec.assets[mesh.file] = path.read_bytes()
    output.parent.mkdir(parents=True, exist_ok=True)
    spec.compile()
    output.write_text('<!-- Generated by beast_mujoco.build_mujoco_models using MjSpec; '
                      'edit sources, not this file. -->\n' + spec.to_xml())
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--absolute', action='store_true')
    parser.add_argument('--description-package', type=Path, help='Robot description source/share directory')
    parser.add_argument('--scene', default='flat', help='flat, none, or a scene MJCF path')
    parser.add_argument('--hardware-config', type=Path, help='YAML file selecting optional hardware groups')
    args = parser.parse_args()
    load_hardware_config(args.hardware_config)
    output = args.output or SIM_PACKAGE / 'mjcf/beast_base.xml'
    print(build(output, args.absolute, scene=args.scene, description_dir=args.description_package,
                hardware_config=args.hardware_config))


if __name__ == '__main__':
    main()
