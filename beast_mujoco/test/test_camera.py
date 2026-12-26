"""Front camera: the model has it and the renderer returns a picture of the right size."""
import mujoco
import pytest

from beast_mujoco.camera import CAMERA, CameraRenderer
from beast_mujoco.simulation import Simulation


def test_model_has_front_camera(build_model):
    assert mujoco.mj_name2id(build_model(), mujoco.mjtObj.mjOBJ_CAMERA, CAMERA) >= 0


def test_render_size_and_content(build_model):
    sim = Simulation(build_model())
    sim.reset()
    renderer = CameraRenderer(160, 120)
    try:
        picture = renderer.render(sim.model, sim.data)
    except Exception as error:   # no EGL on this machine
        pytest.skip(f'no off-screen OpenGL: {str(error).splitlines()[0]}')
    assert picture.shape == (120, 160, 3) and picture.dtype.name == 'uint8'
    assert picture.std() > 1.0   # not one flat colour
    renderer.close()


def test_no_camera_gives_none():
    model = mujoco.MjModel.from_xml_string('<mujoco><worldbody><geom type="plane" size="1 1 .1"/></worldbody></mujoco>')
    assert CameraRenderer().render(model, mujoco.MjData(model)) is None
