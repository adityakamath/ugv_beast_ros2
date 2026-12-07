"""Model generation: the hardware profile decides which sensors and parts the model has."""
import mujoco
import numpy as np
import pytest

from beast_mujoco.build_mujoco_models import SIM_PACKAGE, build, link_poses
from conftest import ROOT


def _names(model, kind, count):
    return {mujoco.mj_id2name(model, kind, i) for i in range(count)}


def _geoms(model):
    return _names(model, mujoco.mjtObj.mjOBJ_GEOM, model.ngeom)


def _sensors(model):
    return _names(model, mujoco.mjtObj.mjOBJ_SENSOR, model.nsensor)


def test_default_model_has_the_planar_drive(build_model):
    model = build_model()
    assert _names(model, mujoco.mjtObj.mjOBJ_ACTUATOR, model.nu) == {'x_velocity', 'y_velocity', 'yaw_velocity'}
    assert _names(model, mujoco.mjtObj.mjOBJ_JOINT, model.njnt) == {'x_joint', 'y_joint', 'yaw_joint'}


def test_default_model_has_a_360_ray_lidar_and_an_imu(build_model):
    sensors = _sensors(build_model())
    assert {f'lidar-{i}' for i in range(360)} <= sensors
    assert {'imu-accel', 'imu-gyro'} <= sensors


def test_lidar_off_removes_the_rays_and_the_mesh(build_model):
    model = build_model({'lidar': False})
    assert not any(name.startswith('lidar-') for name in _sensors(model))
    assert 'laser_link_visual' not in _geoms(model)


def test_lidar_on_has_the_mesh(build_model):
    assert 'laser_link_visual' in _geoms(build_model())


def test_imu_off_removes_the_sensors(build_model):
    sensors = _sensors(build_model({'imu': False}))
    assert not {'imu-accel', 'imu-gyro'} & sensors


@pytest.mark.parametrize('overrides, geom, present', [
    ({}, 'front_camera_link_visual', True),
    ({'camera': False}, 'front_camera_link_visual', False),
    ({'rpi5': False}, 'rpi5_link_visual', False),
    ({}, 'rpi5_link_visual', True),
    ({'camera': False, 'pan_tilt': True}, 'pt_link1_visual', True),
    ({'camera': False, 'camera_3d': True}, '3d_camera_link_visual', True),
])
def test_optional_parts(build_model, overrides, geom, present):
    assert (geom in _geoms(build_model(overrides))) is present


def test_every_mesh_of_the_description_is_in_the_model(build_model):
    meshes = {p.stem for p in (ROOT / 'beast_description/meshes').glob('*.stl')}
    names = _names(build_model({'camera': False, 'pan_tilt': True}), mujoco.mjtObj.mjOBJ_MESH,
                   build_model({'camera': False, 'pan_tilt': True}).nmesh)
    assert names <= meshes
    assert {'beast_base', 'ld06_lidar', 'pt_base'} <= names


def test_mass_comes_from_the_description(build_model):
    base = build_model({'lidar': False, 'camera': False, 'rpi5': False}).body_mass.sum()
    assert base > 2.0
    assert build_model().body_mass.sum() > base


def test_visual_meshes_do_not_collide(build_model):
    model = build_model()
    visual = [i for i in range(model.ngeom)
              if (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, i) or '').endswith('_visual')]
    assert visual and not model.geom_contype[visual].any() and not model.geom_conaffinity[visual].any()


def test_lidar_sits_at_its_urdf_frame(build_model):
    model = build_model()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, 'lidar-0')
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    # laser_frame: laser_joint (0.0443794, 0, 0.0973031) then laser_frame_joint (0, 0, 0.027)
    np.testing.assert_allclose(data.site_xpos[site] - data.xpos[base], [0.0443794, 0, 0.1243031], atol=1e-6)


def test_link_poses_follow_the_joints():
    from beast_mujoco.build_mujoco_models import expand_urdf
    poses = link_poses(expand_urdf(ROOT / 'beast_description'))
    np.testing.assert_allclose(poses['front_camera_link'][:3, 3], [0.0698749, 0, 0.0792561])
    assert 'base_footprint' not in poses


def test_shipped_model_matches_a_fresh_build(build_model):
    shipped = mujoco.MjModel.from_xml_path(str(SIM_PACKAGE / 'mjcf/beast_base.xml'))
    fresh = build_model()
    assert (shipped.nbody, shipped.ngeom, shipped.nsensor, shipped.nu) == \
        (fresh.nbody, fresh.ngeom, fresh.nsensor, fresh.nu)
    assert shipped.body_mass.sum() == pytest.approx(fresh.body_mass.sum())


def test_relative_mesh_paths_build(tmp_path):
    output = build(tmp_path / 'nested' / 'beast.xml', description_dir=ROOT / 'beast_description')
    assert mujoco.MjModel.from_xml_path(str(output)).nu == 3


def test_scene_none_builds_without_a_floor(tmp_path):
    output = build(tmp_path / 'robot.xml', absolute=True, scene='none', description_dir=ROOT / 'beast_description')
    assert 'floor' not in _geoms(mujoco.MjModel.from_xml_path(str(output)))
