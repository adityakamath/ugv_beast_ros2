"""ROS/GUI-independent commands, stepping, reset and state for the Beast."""
import math
from types import MappingProxyType

import mujoco
import numpy as np

ACTUATORS = ('x_velocity', 'y_velocity', 'yaw_velocity')


def finite_vector(value, size, label):
    value = np.asarray(value, dtype=float)
    if value.shape != (size,) or not np.isfinite(value).all():
        raise ValueError(f'{label} must contain {size} finite values')
    return value


class RobotBindings:
    """Resolve the robot's named elements once against a compiled model."""

    def __init__(self, model):
        self.model = model

        def required(kind, name):
            result = mujoco.mj_name2id(model, kind, name)
            if result < 0:
                raise ValueError(f'Missing robot element: {name}')
            return result

        self.base = required(mujoco.mjtObj.mjOBJ_BODY, 'base_link')
        self.yaw_joint = required(mujoco.mjtObj.mjOBJ_JOINT, 'yaw_joint')
        if model.nu != len(ACTUATORS):
            raise ValueError('The Beast requires exactly the x, y and yaw actuators')
        self.actuators = tuple(required(mujoco.mjtObj.mjOBJ_ACTUATOR, name) for name in ACTUATORS)
        self.sensor_ids = MappingProxyType(
            {name: i for i in range(model.nsensor)
             if (name := mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_SENSOR, i))})
        # lidar-0..lidar-N-1, one rangefinder per ray, counter-clockwise from +x
        lidar = sorted((int(name.rsplit('-', 1)[1]), i) for name, i in self.sensor_ids.items()
                       if name.startswith('lidar-'))
        self.lidar_adr = np.array([model.sensor_adr[i] for _, i in lidar], dtype=int)

    def numeric(self, name):
        result = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_NUMERIC, name)
        if result < 0:
            raise ValueError(f'Missing robot metadata: {name}; regenerate the model')
        return self.model.numeric(result).data.copy()


class RobotControl:
    """Body velocity commands [vx, wz]; limits constrain commands, not physical state."""

    def __init__(self, model, bindings=None):
        self.model = model
        self.bindings = bindings or RobotBindings(model)
        self.actuators = list(self.bindings.actuators)
        self.base_limits = finite_vector(self.bindings.numeric('base_velocity_limits'), 2, 'base limits')
        if np.any(self.base_limits <= 0):
            raise ValueError('Velocity limits must be positive')

    def limit(self, command):
        """The body velocity scaled to stay within the limits, keeping the curvature."""
        command = finite_vector(command, 2, 'body velocity')
        return command / max(1.0, *np.abs(command) / self.base_limits)

    def action(self, value):
        return np.clip(finite_vector(value, 2, 'action'), -1, 1)


class Simulation:
    """One model/data owner. No wall-clock pacing, rendering or ROS imports.

    step(count, action) holds a normalized [vx, wz] action for count physics ticks;
    step(count) keeps the last command() going.
    """

    def __init__(self, model):
        self.model = model
        self.data = mujoco.MjData(model)
        self.robot = RobotBindings(model)
        self.control = RobotControl(model, self.robot)
        self.body_command = np.zeros(2)
        self.ready = False

    def steps_for(self, seconds):
        if not np.isfinite(seconds) or seconds <= 0:
            raise ValueError('Control interval must be finite and positive')
        ratio = seconds / self.model.opt.timestep
        if abs(ratio - round(ratio)) > 1e-8 or round(ratio) < 1:
            raise ValueError('Control interval must be an integer multiple of the physics timestep')
        return round(ratio)

    def reset(self, settle_seconds=.5):
        if not np.isfinite(settle_seconds) or settle_seconds < 0:
            raise ValueError('Settling duration must be finite and nonnegative')
        mujoco.mj_resetData(self.model, self.data)
        self.body_command = np.zeros(2)
        self.ready = True
        self.step(round(settle_seconds / self.model.opt.timestep))
        self.data.time = 0.
        mujoco.mj_forward(self.model, self.data)
        return self.observation()

    def command(self, body_velocity):
        """Drive at [vx m/s, wz rad/s]."""
        self.body_command = self.control.limit(body_velocity)

    def stop(self):
        """Zero the velocity command without teleporting the robot."""
        self.body_command = np.zeros(2)
        self.data.ctrl[self.control.actuators] = 0.

    def step(self, count=1, action=None):
        if not self.ready:
            raise RuntimeError('Call reset() before stepping')
        if not isinstance(count, (int, np.integer)) or isinstance(count, bool) or count < 0:
            raise ValueError('Physics step count must be a nonnegative integer')
        if action is not None:
            self.body_command = self.control.action(action) * self.control.base_limits
        for _ in range(count):
            self._drive()
            mujoco.mj_step(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        if not (np.isfinite(self.data.qpos).all() and np.isfinite(self.data.qvel).all()
                and np.isfinite(self.data.sensordata).all()):
            raise FloatingPointError('Non-finite MuJoCo state')

    def _drive(self):
        """Set the slide velocities along the current heading, and the yaw rate."""
        vx, wz = self.body_command
        yaw = self.data.qpos[self.model.jnt_qposadr[self.robot.yaw_joint]]
        self.data.ctrl[self.control.actuators] = (vx * math.cos(yaw), vx * math.sin(yaw), wz)

    def pose(self):
        """[x, y, yaw] of base_link."""
        rotation = self.data.xmat[self.robot.base].reshape(3, 3)
        return np.r_[self.data.xpos[self.robot.base, :2], math.atan2(rotation[1, 0], rotation[0, 0])]

    def scan(self):
        """LiDAR ranges with the no-hit -1 as +inf (REP-117), or None if the model has no LiDAR."""
        if not len(self.robot.lidar_adr):
            return None
        ranges = self.data.sensordata[self.robot.lidar_adr].copy()
        ranges[ranges < 0] = np.inf
        return ranges

    def observation(self):
        return {'qpos': self.data.qpos.copy(), 'qvel': self.data.qvel.copy(),
                'sensors': self.data.sensordata.copy(), 'scan': self.scan()}

    def info(self):
        return {'sim_time': float(self.data.time), 'actuator_commands': self.data.ctrl.copy(),
                'contacts': int(self.data.ncon),
                'warning_count': sum(int(w.number) for w in self.data.warning)}
