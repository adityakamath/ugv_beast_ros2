# Beast Bringup

Top-level launch for the Beast: it validates the hardware profile and brings up the control board interface, joystick teleoperation, localization (EKF), SLAM and Nav2, the LiDAR and the diagnostics, in a namespace if one is set.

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
| `mission` | `""` | Navigation: `map` (static map, no localization), `slam` or `amcl`; empty picks `slam` without `map_name`, `amcl` with it. With a LiDAR only |
| `map_name` | `""` | Subdirectory of `beast_navigation/maps/` to load |
| `wp_loops` | `0` | Waypoint patrol passes; `0` loops forever |
| `use_composition` | `false` | Load the Nav2 nodes into one container |
| `use_sim_time` | `false` | Use `/clock` from a simulator instead of system time |
| `joy` | `false` | Start `joy_node` on this robot; leave `false` when `/joy` comes from another device |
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

`beast.launch.py` checks the profile, `fusion_mode`, `diagnostics` and the `namespace` (a valid ROS name) before anything starts. Inside the namespace it then includes `beast_control`'s `control.launch.py` (with the odometry transform off). With a LiDAR it adds the LiDAR launch and `beast_navigation`'s `navigation.launch.py` (EKF, SLAM or AMCL, Nav2); without one it adds only the EKF, and teleoperation drives the base directly. The diagnostic aggregator runs when `diagnostics` is on, passing the profile and a TF frame prefix (`robot1/` for `namespace:=robot1`, empty otherwise).

The LiDAR plugs into the ESP32 board, which passes it to the Pi over USB-C; it appears as `/dev/ttyACM0`. No udev rule is shipped; add one if other USB serial devices make that name ambiguous.

## Driving

Publish `/joy` from a gamepad (Xbox 360 mapping) or start `joy_node` here with `joy:=true`; the button map is in the [`beast_control` README](../beast_control/README.md#teleoperation). Navigation, SLAM and the EKF values are untuned on the Beast.

## Tests

```bash
pytest test -q
```
