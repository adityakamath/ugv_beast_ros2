# Beast ROS 2

[![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical-blue?logo=ros)](https://docs.ros.org)
[![CI](https://github.com/adityakamath/ugv_beast_ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/adityakamath/ugv_beast_ros2/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

ROS 2 software stack for the Waveshare UGV Beast tracked robot with a Raspberry Pi 5. It provides the robot description with an optional LiDAR and camera, and the launch files that publish it. The interface to the robot's ESP32 control board, navigation and a MuJoCo simulation are not implemented yet.

> [!NOTE]
> **The `main` branch supports ROS 2 Lyrical only.**

## ⚠️ Safety and Warnings

**This is a real, motorized robot.** This repository does not talk to the motor controller yet, so nothing here commands the tracks.

This repository is a work in progress and includes experimental and AI-generated content. Expect breaking changes. No warranty, express or implied — see [LICENSE](LICENSE).

The supported robot is the tracked base with a Raspberry Pi 5 and optional sensor assemblies. The default hardware profile enables the LiDAR and the front camera.

## Hardware configuration

Edit [`beast_bringup/config/hardware.yaml`](beast_bringup/config/hardware.yaml)
to match the fitted hardware, then launch normally:

| Setting | Default | Controls |
|---------|---------|----------|
| `lidar` | `true` | LD19/LD06/D500 LiDAR on the top-deck mounting points |
| `camera` | `true` | Camera from the Beast pan-tilt, fixed on the front mounting points |
| `camera_3d` | `false` | Waveshare 3D camera box on the front mounting points; not together with `camera` |
| `pan_tilt` | `false` | Waveshare pan-tilt with its own camera; not together with `camera` |
| `imu` | `true` | IMU frame of the Beast's sub-controller board |
| `rpi5` | `true` | Raspberry Pi 5; `false` removes it for an alternative computer |

The switches are independent. Bringup passes the selected file to control and Xacro:

```mermaid
flowchart LR
    H[("hardware.yaml")] --> BR["beast_bringup"]
    BR -->|"passes the file"| CT["beast_control"]
    CT --> XA["Xacro: the URDF with only<br/>the fitted assemblies"]
    XA --> RSP["robot_state_publisher"]
```

Missing keys use the defaults above; unknown keys and non-boolean values
are rejected. For another profile, use `hardware_config:=/path/to/hardware.yaml`.

## Contents

| Package | Purpose |
|---------|---------|
| [`beast_bringup`](beast_bringup/README.md) | Top-level launch file that brings up the whole system, and the hardware profile |
| [`beast_control`](beast_control/README.md) | Robot state publishing from the URDF; the interface to the ESP32 control board is not implemented yet |
| [`beast_description`](beast_description/README.md) | URDF models and meshes for the tracked base |
| [`beast_mujoco`](beast_mujoco/README.md) | Placeholder for the MuJoCo simulation |
| [`beast_navigation`](beast_navigation/README.md) | Placeholder for Nav2 and SLAM |

## Hardware

| Component | Details |
|-----------|---------|
| Base | Waveshare UGV Beast tracked chassis |
| Computer | Raspberry Pi 5 |
| Control board | ESP32-based sub-controller: drives the motors, with the IMU and encoders onboard |
| LiDAR | LD19/LD06/D500 (the same device), optional |
| Camera | Camera from the Beast pan-tilt, on the front mounting points, optional |

## Installation

Requires ROS 2 Lyrical (`xacro`, `robot_state_publisher` and `joint_state_publisher` are installed by `rosdep` below).

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/ros2_ws/src
git clone https://github.com/adityakamath/ugv_beast_ros2.git
cd ~/ros2_ws
rosdep install --from-paths src/ugv_beast_ros2 --ignore-src -r -y --rosdistro $ROS_DISTRO
colcon build --symlink-install --packages-up-to beast_bringup
source install/setup.bash
```

- `rosdep` needs `sudo rosdep init && rosdep update` once.
- `--symlink-install` links the installed URDF, meshes and configs to the source tree, so edits take effect without a rebuild. Always build with it.

## Running

```bash
ros2 launch beast_bringup beast.launch.py                   # base with the LiDAR and camera from hardware.yaml
ros2 launch beast_bringup beast.launch.py namespace:=robot1 # every node and TF frame under robot1
```

Then check the model from a second terminal (`source install/setup.bash` first):

```bash
ros2 topic echo /robot_description --once --field data | head -3
ros2 run tf2_ros tf2_echo base_footprint laser_frame        # LiDAR frame, with the default profile
```

### Launch arguments

The arguments for `beast.launch.py` (`--show-arguments` lists them all):

| Argument | Default | Description |
|----------|---------|-------------|
| `hardware_config` | `beast_bringup/config/hardware.yaml` | Hardware profile; edit the default file or select another YAML |
| `namespace` | `""` | Robot namespace, e.g. `robot1`; see [Running with a namespace](#running-with-a-namespace) |

### Running with a namespace

```bash
ros2 launch beast_bringup beast.launch.py namespace:=robot1
```

Every node and topic moves under `/robot1/` (`/robot1/robot_description`, `/robot1/joint_states`, ...) and every TF frame gets a `robot1/` prefix (`robot1/base_footprint`, `robot1/laser_frame`, ...). All robots share the one global `/tf`, so units on the same network no longer collide. Leave `namespace` empty (the default) and nothing changes: same names, same frames.

## Development

| To do this | Look here |
|------------|-----------|
| Change the launch or add a launch argument | `beast_bringup/launch/beast.launch.py` (forwards to `beast_control/launch/control.launch.py`) |
| Change the robot model | `beast_description/urdf/` (`base.urdf.xacro`, `base.module.xacro`, the per-sensor `*.module.xacro` files, `base.common.xacro`) |
| Move or re-orient a sensor (LiDAR, camera, pan-tilt, Raspberry Pi 5, IMU) | the offsets in `beast_description/urdf/base.common.xacro`, then regenerate (below) |

After editing the URDF, regenerate the pre-built files:

```bash
python3 beast_description/test/test_urdf_xacro.py --write       # urdf/base.urdf and urdf/base_lidar_camera.urdf
```

Run the tests from a built and sourced workspace, from the workspace root, after `pip install -r src/ugv_beast_ros2/requirements-dev.txt` (lint with `ruff check .`):

```bash
pytest src/ugv_beast_ros2/{beast_description,beast_control,beast_bringup}/test
```

## License

Apache License 2.0 - See [LICENSE](LICENSE) file.
