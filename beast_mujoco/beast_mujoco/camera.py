"""Off-screen rendering of the simulated front camera (needs EGL or OSMesa; MUJOCO_GL picks the backend)."""
import os

os.environ.setdefault('MUJOCO_GL', 'egl')

import mujoco  # noqa: E402  (after MUJOCO_GL)

CAMERA = 'front_camera'


class CameraRenderer:
    """One renderer for the current model; a new model (a changed room) gets a new renderer."""

    def __init__(self, width=320, height=240):
        self.width, self.height = int(width), int(height)
        self._model, self._renderer = None, None
        self._options = mujoco.MjvOption()
        self._options.flags[mujoco.mjtVisFlag.mjVIS_RANGEFINDER] = False   # the lidar rays are not part of the picture

    def render(self, model, data):
        """An H x W x 3 uint8 RGB picture from the camera, or None if the model has no such camera."""
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, CAMERA) < 0:
            return None
        if model is not self._model:
            self.close()
            self._renderer = mujoco.Renderer(model, self.height, self.width)
            self._model = model
        self._renderer.update_scene(data, camera=CAMERA, scene_option=self._options)
        return self._renderer.render()

    def close(self):
        if self._renderer is not None:
            self._renderer.close()
        self._model, self._renderer = None, None
