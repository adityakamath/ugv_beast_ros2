# Beast Bringup

Top-level launch for the Beast: it validates the hardware profile and brings up the robot, in a namespace if one is set.

## Contents

| Path | Purpose |
|------|---------|
| `launch/beast.launch.py` | The top-level launch file; forwards to `beast_control/launch/control.launch.py` |
| `config/hardware.yaml` | The hardware profile: which optional assemblies are fitted |

## Requirements

ROS 2 Lyrical with `beast_control` and `beast_description`.

## Running

```bash
ros2 launch beast_bringup beast.launch.py                       # base with the LiDAR and camera from hardware.yaml
ros2 launch beast_bringup beast.launch.py namespace:=robot1     # every node and TF frame under robot1
```

### Launch arguments

The arguments for `beast.launch.py` (`--show-arguments` lists them all):

| Argument | Default | Description |
|----------|---------|-------------|
| `hardware_config` | `beast_bringup/config/hardware.yaml` | Hardware profile; edit the default file or select another YAML |
| `namespace` | `""` | Robot namespace, e.g. `robot1`; nodes and topics move under `/robot1/` and TF frames get a `robot1/` prefix |

## Configuration

Edit `config/hardware.yaml`; all keys are booleans:

| Setting | Default | Controls |
|---------|---------|----------|
| `lidar` | `true` | LD19/LD06/D500 LiDAR |
| `camera` | `true` | Front camera |
| `camera_3d` | `false` | Waveshare 3D camera box; not together with `camera` |
| `pan_tilt` | `false` | Pan-tilt with its own camera; not together with `camera` |
| `imu` | `true` | IMU frame |
| `rpi5` | `true` | Raspberry Pi 5 mesh |

Missing keys use the defaults; unknown keys and non-boolean values stop the launch with an error.

## How it works

`beast.launch.py` checks the profile and the `namespace` (a valid ROS name), then includes `beast_control`'s `control.launch.py` inside the namespace, passing the profile and a TF frame prefix (`robot1/` for `namespace:=robot1`, empty otherwise).

## Tests

```bash
pytest test -q
```
