# Beast MuJoCo

Simulation of the tracked base and the configured sensors, generated from the base URDF. It runs standalone, without ROS: a model builder, a simulation class and a benchmark. The ROS side (running `beast_bringup` against the model) is not implemented yet.

## Contents

| Path | Purpose |
|------|---------|
| `beast_mujoco/build_mujoco_models.py` | Builds the model from the URDF, the hardware profile and `config/mujoco.yaml` |
| `beast_mujoco/simulation.py` | The simulation without ROS: reset, command, step, pose, scan |
| `beast_mujoco/benchmark_mujoco.py` | Open-loop motion benchmark |
| `beast_mujoco/hardware_config.py` | Loads and validates `hardware.yaml`; `beast_bringup` uses it too |
| `beast_mujoco/paths.py` | Locates the sibling packages' files, with `*_SHARE` environment overrides |
| `config/mujoco.yaml` | Physics, drive and LiDAR parameters |
| `mjcf/` | The `scenes/` and the pre-built `beast_base.xml` model |

## Requirements

`pip3 install --break-system-packages -r requirements.txt` (MuJoCo 3.13, NumPy, SciPy, Xacro, PyYAML).

## Running

From this package's directory:

```bash
python3 -m beast_mujoco.build_mujoco_models                                  # regenerate mjcf/beast_base.xml
python3 -m beast_mujoco.build_mujoco_models --output /tmp/beast.xml --hardware-config /path/to/hardware.yaml
python3 -m beast_mujoco.benchmark_mujoco --output /tmp/benchmark.json
```

```python
import mujoco
from beast_mujoco.simulation import Simulation

simulation = Simulation(mujoco.MjModel.from_xml_path('mjcf/beast_base.xml'))
simulation.reset()
simulation.command([0.2, 0.5])          # vx m/s, wz rad/s
simulation.step(simulation.steps_for(1.0))
print(simulation.pose(), simulation.scan())
```

### Arguments of `build_mujoco_models`

| Argument | Default | Description |
|----------|---------|-------------|
| `--output` | `mjcf/beast_base.xml` | Where to write the model |
| `--absolute` | off | Absolute mesh paths, for a temporary model |
| `--scene` | `flat` | `flat`, `none`, or the path of a scene MJCF |
| `--hardware-config` | `beast_bringup/config/hardware.yaml` | Hardware profile |
| `--description-package` | the installed `beast_description` | Source or share directory of the description |

## How it works

The builder expands `beast_description`'s Xacro for the hardware profile and turns every mesh link into a non-colliding geom with the URDF's mass, so a disabled assembly disappears from the model. The chassis collides as one box. The IMU and the LiDAR (360 rangefinder rays at `laser_frame`) are sensors at their URDF frames.

The tracks are a planar drive, not a physical track model: two slides and a yaw hinge with velocity actuators. `Simulation` sets the slide velocities along the current heading, so the robot cannot slip sideways, pitch or roll, drives exactly the commanded arcs, and still collides with the scene. Commands are limited to `command.base_velocity` in `config/mujoco.yaml`, keeping the curvature. Slip, track dynamics and slopes are not simulated.

## Tests

```bash
pytest test -q
```
