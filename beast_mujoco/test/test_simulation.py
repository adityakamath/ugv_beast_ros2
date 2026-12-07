"""Standalone simulation: commands, limits, determinism and sensors."""
import math

import mujoco
import numpy as np
import pytest

from beast_mujoco.simulation import Simulation

WALL = """<mujoco model="wall">
  <worldbody>
    <geom name="floor" type="plane" size="0 0 0.05"/>
    <geom name="wall" type="box" pos="1.5 0 0.5" size="0.05 2 0.5"/>
  </worldbody>
</mujoco>"""


@pytest.fixture
def sim(build_model):
    simulation = Simulation(build_model())
    simulation.reset()
    return simulation


def _drive(sim, command, seconds=2.0):
    start = sim.pose()
    sim.command(command)
    sim.step(round(seconds / sim.model.opt.timestep))
    return sim.pose() - start


def test_forward_and_reverse(sim):
    forward = _drive(sim, [0.3, 0])
    assert forward[0] == pytest.approx(0.6, abs=0.08)
    assert abs(forward[1]) < 1e-3 and abs(forward[2]) < 1e-3
    sim.reset()
    assert _drive(sim, [-0.3, 0])[0] == pytest.approx(-0.6, abs=0.08)


def test_turn_in_place(sim):
    turn = _drive(sim, [0, 1.0])
    assert turn[2] == pytest.approx(2.0, abs=0.1)
    assert np.hypot(turn[0], turn[1]) < 0.01
    sim.reset()
    assert _drive(sim, [0, -1.0])[2] == pytest.approx(-2.0, abs=0.1)


def test_arc_follows_the_commanded_curvature(sim):
    sim.command([0.2, 0.5])
    sim.step(round(4.0 / sim.model.opt.timestep))
    x, y, yaw = sim.pose()
    radius = 0.2 / 0.5
    assert yaw == pytest.approx(2.0, abs=0.15)
    assert math.hypot(x, y - radius) == pytest.approx(radius, abs=0.05)


def test_commands_are_limited_keeping_the_curvature(sim):
    np.testing.assert_allclose(sim.control.limit([5.0, 1.0]), [0.5, 0.1])
    np.testing.assert_allclose(sim.control.limit([0.1, 8.0]), [0.025, 2.0])
    np.testing.assert_allclose(sim.control.limit([0.1, 0.1]), [0.1, 0.1])


@pytest.mark.parametrize('command', [[0.1], [0.1, 0.0, 0.0], [float('nan'), 0.0], [float('inf'), 0.0]])
def test_bad_commands_are_rejected(sim, command):
    with pytest.raises(ValueError):
        sim.command(command)


def test_normalized_actions_scale_to_the_limits(sim):
    start = sim.pose()
    sim.step(round(2.0 / sim.model.opt.timestep), action=[1.0, 0.0])
    assert (sim.pose() - start)[0] == pytest.approx(0.95, abs=0.15)
    sim.step(5, action=[9.0, 0.0])  # clipped to 1
    np.testing.assert_allclose(sim.body_command, [0.5, 0.0])


def test_stop_zeroes_the_commands_without_moving_the_robot(sim):
    sim.command([0.3, 0.5])
    sim.step(100)
    pose = sim.pose()
    sim.stop()
    assert not sim.data.ctrl.any() and not sim.body_command.any()
    assert sim.pose() == pytest.approx(pose)
    sim.step(5)
    assert np.linalg.norm(sim.pose()[:2] - pose[:2]) < 0.01


def test_reset_is_repeatable(build_model):
    a, b = Simulation(build_model()), Simulation(build_model())
    for simulation in (a, b):
        simulation.reset()
        simulation.step(200, action=[0.4, -0.3])
    np.testing.assert_allclose(a.data.qpos, b.data.qpos, atol=1e-12)
    a.reset()
    np.testing.assert_allclose(a.data.qpos, 0, atol=1e-9)
    assert a.data.time == 0


def test_step_before_reset_is_an_error(build_model):
    with pytest.raises(RuntimeError, match='reset'):
        Simulation(build_model()).step()


def test_control_interval_must_match_the_timestep(sim):
    assert sim.steps_for(0.02) == 10
    for bad in (0.0, -1.0, 0.0031, float('nan')):
        with pytest.raises(ValueError):
            sim.steps_for(bad)


def test_the_robot_stays_on_the_floor(sim):
    _drive(sim, [0.5, 1.0])
    assert sim.data.xpos[sim.robot.base][2] == pytest.approx(0.021, abs=1e-6)


def test_lidar_sees_a_wall(tmp_path, build_model):
    scene = tmp_path / 'wall.xml'
    scene.write_text(WALL)
    from beast_mujoco.build_mujoco_models import build
    from conftest import ROOT
    output = build(tmp_path / 'robot.xml', absolute=True, scene=scene, description_dir=ROOT / 'beast_description')
    simulation = Simulation(mujoco.MjModel.from_xml_path(str(output)))
    simulation.reset()
    scan = simulation.scan()
    assert len(scan) == 360
    # The LiDAR is 0.045 m ahead of base_link: the wall face is at x=1.45
    assert scan[0] == pytest.approx(1.45 - 0.0443794 - 0.00046009, abs=0.01)
    assert np.isinf(scan[180])
    assert scan[90] == pytest.approx(np.inf) or scan[90] > 1.9


def test_scan_is_none_without_a_lidar(build_model):
    simulation = Simulation(build_model({'lidar': False}))
    simulation.reset()
    assert simulation.scan() is None


def test_gyro_reads_the_yaw_rate(sim):
    sim.command([0, 1.0])
    sim.step(1000)
    gyro = sim.data.sensordata[sim.model.sensor_adr[sim.robot.sensor_ids['imu-gyro']]:][:3]
    assert gyro[2] == pytest.approx(1.0, abs=0.05)
    assert abs(gyro[0]) < 1e-3


def test_observation_and_info(sim):
    observation, info = sim.observation(), sim.info()
    assert set(observation) == {'qpos', 'qvel', 'sensors', 'scan'}
    assert info['warning_count'] == 0 and info['sim_time'] == pytest.approx(0, abs=1e-9)
