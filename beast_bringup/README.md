# Beast Bringup

Top-level launch for the Beast: it validates the hardware profile and brings up the control board interface, the EKF, the LiDAR and the diagnostics, in a namespace if one is set.

## Contents

| Path | Purpose |
|------|---------|
| `launch/beast.launch.py` | The top-level launch file |
| `launch/laser.launch.py` | The LD19/LD06 LiDAR driver (`ldlidar_ros2`), started when `lidar` is on |
| `config/hardware.yaml` | The hardware profile: which optional assemblies are fitted |
| `config/laser.yaml` | LiDAR serial port (`/dev/ttyACM0`), baud rate, range and the angle crop. `product_name` is `LDLiDAR_LD19` (the LD06 and LD19 are the same device) |
| `config/diagnostic_aggregator.yaml` | Groups the control board's diagnostics under `Beast` |

## Requirements

ROS 2 Lyrical with `beast_control`, `beast_description`, `beast_mujoco`, `beast_navigation`, `diagnostic_aggregator` and the `ldlidar_ros2` submodule (`git submodule update --init --recursive`).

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
| `fusion_mode` | `base` | EKF inputs: `base` (wheel odometry + gyro) or `odom` (wheel odometry only; required when `imu` is `false`) |
| `diagnostics` | `true` | Run the diagnostic aggregator (`/diagnostics_agg`) |
| `namespace` | `""` | Robot namespace, e.g. `robot1`; nodes and topics move under `/robot1/` and TF frames get a `robot1/` prefix |

## Configuration

Edit `config/hardware.yaml`; all keys are booleans:

| Setting | Default | Controls |
|---------|---------|----------|
| `lidar` | `true` | LD19/LD06/D500 LiDAR; `false` skips its driver |
| `camera` | `true` | Front camera |
| `camera_3d` | `false` | Waveshare 3D camera box; not together with `camera` |
| `pan_tilt` | `false` | Pan-tilt with its own camera; not together with `camera` |
| `imu` | `true` | IMU frame; `false` requires `fusion_mode:=odom` |
| `rpi5` | `true` | Raspberry Pi 5 mesh |

Missing keys use the defaults; unknown keys and non-boolean values stop the launch with an error.

## How it works

`beast.launch.py` checks the profile, `fusion_mode`, `diagnostics` and the `namespace` (a valid ROS name) before anything starts. Inside the namespace it then includes `beast_control`'s `control.launch.py` (with the odometry transform off), `beast_navigation`'s `ekf.launch.py`, the LiDAR launch if `lidar` is on, and the diagnostic aggregator, passing the profile and a TF frame prefix (`robot1/` for `namespace:=robot1`, empty otherwise).

The LiDAR plugs into the ESP32 board, which passes it to the Pi over USB-C; it appears as `/dev/ttyACM0`. No udev rule is shipped; add one if other USB serial devices make that name ambiguous.

## Tests

```bash
pytest test -q
```
