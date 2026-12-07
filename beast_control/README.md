# Beast Control

The robot state for the Beast: the URDF for the selected hardware profile and the joint states that put every frame in TF. The interface to the Beast's ESP32 control board (motors, encoders, IMU) is not implemented yet; it will live in this package, without `ros2_control`.

## Contents

| Path | Purpose |
|------|---------|
| `launch/control.launch.py` | `robot_state_publisher` with the URDF from `beast_description`, and `joint_state_publisher` |

## Requirements

ROS 2 Lyrical with `xacro`, `robot_state_publisher` and `joint_state_publisher`.

## Running

`beast_bringup` normally includes this launch file. To run it on its own:

```bash
ros2 launch beast_control control.launch.py
```

### Launch arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `hardware_config` | `beast_bringup/config/hardware.yaml` | Hardware profile passed to Xacro |
| `frame_prefix` | `""` | TF frame prefix, e.g. `robot1/`; `beast_bringup` sets it from `namespace` |

## How it works

The launch file expands `beast_description/urdf/base.urdf.xacro` with the hardware profile into `robot_description`, and gives it to `robot_state_publisher` together with `frame_prefix`. `joint_state_publisher` publishes zero joint states, so the wheel and pan-tilt frames appear in TF.

## Tests

```bash
pytest test -q
```
