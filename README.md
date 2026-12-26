# Beast ROS 2

[![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical-blue?logo=ros)](https://docs.ros.org)
[![CI](https://github.com/adityakamath/ugv_beast_ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/adityakamath/ugv_beast_ros2/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

ROS 2 software stack for the Waveshare UGV Beast tracked robot with a Raspberry Pi 5. It provides the robot description with an optional LiDAR and camera, the interface to the robot's ESP32 control board (drive, IMU, encoders, battery), an EKF for the odometry, diagnostics, and a standalone MuJoCo simulation. Autonomous exploration with SLAM and Nav2 runs in simulation; it has not been run on the robot.

> [!NOTE]
> **The `main` branch supports ROS 2 Lyrical only.**

## ⚠️ Safety and Warnings

**This is a real, motorized robot.** `beast_control` drives the tracks from `cmd_vel` and stops them after 0.5 s without a command, but this has not been run on the robot yet: test with the tracks off the ground first.

This repository is a work in progress and includes experimental and AI-generated content. Expect breaking changes. No warranty, express or implied — see [LICENSE](LICENSE).

The supported robot is the tracked base with a Raspberry Pi 5 and optional sensor assemblies. The default hardware profile enables the LiDAR and the front camera.

## Hardware configuration

Edit [`beast_bringup/config/hardware.yaml`](beast_bringup/config/hardware.yaml)
to match the fitted hardware, then launch normally:

| Setting | Default | Controls |
|---------|---------|----------|
| `lidar` | `true` | LD19/LD06/D500 LiDAR on the top-deck mounting points; `false` also skips its driver |
| `camera` | `true` | Camera from the Beast pan-tilt, fixed on the front mounting points |
| `camera_3d` | `false` | Waveshare 3D camera box on the front mounting points; not together with `camera` |
| `pan_tilt` | `false` | Waveshare pan-tilt with its own camera; not together with `camera` |
| `imu` | `true` | IMU frame of the ESP32 control board; `false` requires `fusion_mode:=odom` |
| `rpi5` | `true` | Raspberry Pi 5; `false` removes it for an alternative computer |

The switches are independent. Bringup reads the selected file, starts the LiDAR driver only when `lidar` is on, and passes it to control and Xacro:

```mermaid
flowchart LR
    H[("hardware.yaml")] --> BR["beast_bringup"]
    BR -->|"lidar: true"| LD["ldlidar_ros2<br/>driver"]
    BR -->|"passes the file"| CT["beast_control"]
    CT --> XA["Xacro: the URDF with only<br/>the fitted assemblies"]
    XA --> RSP["robot_state_publisher"]
    CT --> ES["esp32_node<br/>ESP32 control board"]
    ES -->|"odom, imu/data_raw"| EKF["beast_navigation<br/>EKF"]
```

Missing keys use the defaults above; unknown keys and non-boolean values
are rejected. For another profile, use `hardware_config:=/path/to/hardware.yaml`.

## Contents

| Package | Purpose |
|---------|---------|
| [`beast_bringup`](beast_bringup/README.md) | Top-level launch file that brings up the whole system, the LiDAR launch, the diagnostics config and the hardware profile |
| [`beast_control`](beast_control/README.md) | `esp32_node`, the interface to the ESP32 control board (no `ros2_control`), joystick teleoperation, the emergency stop and robot state publishing from the URDF |
| [`beast_description`](beast_description/README.md) | URDF models and meshes for the tracked base |
| [`beast_mujoco`](beast_mujoco/README.md) | MuJoCo model built from the URDF, and a standalone simulation without ROS |
| [`beast_navigation`](beast_navigation/README.md) | The `robot_localization` EKF, SLAM Toolbox and Nav2 for the differential drive (untuned) |
| [`modules/ldlidar_ros2`](https://github.com/adityakamath/ldlidar_ros2) | LD19/LD06 LiDAR driver (git submodule) |

## Hardware

| Component | Details |
|-----------|---------|
| Base | Waveshare UGV Beast tracked chassis |
| Computer | Raspberry Pi 5 |
| Control board | ESP32-based sub-controller: drives the motors, with the IMU and encoders onboard; the Pi talks to it over UART (`/dev/ttyAMA0`) |
| LiDAR | LD19/LD06/D500 (the same device), optional; plugs into the ESP32 board, which passes it to the Pi over USB-C (`/dev/ttyACM0`) |
| Camera | Camera from the Beast pan-tilt, on the front mounting points, optional |

## Installation

Requires ROS 2 Lyrical; `rosdep` below installs the ROS packages and `python3-serial`. `beast_mujoco` also needs `pip3 install --break-system-packages -r src/ugv_beast_ros2/beast_mujoco/requirements.txt`.

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/ros2_ws/src
git clone --recurse-submodules https://github.com/adityakamath/ugv_beast_ros2.git
cd ~/ros2_ws
rosdep install --from-paths src/ugv_beast_ros2 --ignore-src -r -y --rosdistro $ROS_DISTRO
colcon build --symlink-install --packages-up-to beast_bringup
source install/setup.bash
```

- `--recurse-submodules` fetches the LiDAR driver and its SDK; without it, run `git submodule update --init --recursive`.
- `rosdep` needs `sudo rosdep init && rosdep update` once.
- `--symlink-install` links the installed URDF, meshes and configs to the source tree, so edits take effect without a rebuild. Always build with it.

## Running

```bash
ros2 launch beast_bringup beast.launch.py                   # base with the LiDAR and camera from hardware.yaml
ros2 launch beast_bringup beast.launch.py namespace:=robot1 # every node and TF frame under robot1
```

Then check the model from a second terminal (`source install/setup.bash` first):

```bash
ros2 topic echo /robot_description --once --field data --qos-durability transient_local --qos-reliability reliable | head -3
ros2 run tf2_ros tf2_echo base_footprint laser_frame        # LiDAR frame, with the default profile
ros2 topic echo /diagnostics_agg --once                     # control board and battery status
```

### Launch arguments

The arguments for `beast.launch.py` (`--show-arguments` lists them all):

| Argument | Default | Description |
|----------|---------|-------------|
| `hardware_config` | `beast_bringup/config/hardware.yaml` | Hardware profile; edit the default file or select another YAML |
| `fusion_mode` | `base` | EKF inputs: `base` (wheel odometry + gyro) or `odom` (wheel odometry only; required when `imu` is `false`) |
| `diagnostics` | `true` | Run the diagnostic aggregator that summarizes the control board and battery |
| `sim` | `false` | Run in MuJoCo in place of the ESP32 board and the LiDAR driver |
| `scene` | `studio` | Simulation only: a scene in `beast_mujoco/mjcf/scenes`, an MJCF path, or `cyberwave` |
| `mission` | `""` | `map` (SLAM mapping), `slam` (localize on a map) or `amcl`; empty picks `amcl` when `map_name` is set, else `map`. With a LiDAR only |
| `map_name` | `""` | Subdirectory of `beast_navigation/maps/` to load |
| `wp_loops` | `0` | Waypoint patrol passes; `0` loops forever |
| `use_composition` | `false` | Load the Nav2 nodes into one container |
| `use_sim_time` | `false` | Use `/clock` from a simulator instead of system time |
| `namespace` | `""` | Robot namespace, e.g. `robot1`; see [Running with a namespace](#running-with-a-namespace) |

### Driving with the keyboard

Teleoperation goes through the collision monitor, as Nav2 goals do. Drive from a second terminal (or from a
Cyberwave twin through the bridge below):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r cmd_vel:=cmd_vel_teleop
```

### Simulated autonomous mapping

MuJoCo stands in for the robot; the EKF, SLAM Toolbox, Nav2 and the velocity chain are the same as on the Beast. The default scene is `studio`; `scene:=cyberwave` is the room of the Cyberwave environment. With `CYBERWAVE_API_KEY`, `CYBERWAVE_TWIN_UUID` and `BEAST_ANCHOR` set, `sim_node` reads it at start and applies edits while running (`live_scene`, `scene_period`); only procedural primitives are taken, and the doorway is closed with a sill. Without them it uses the bundled copy `mjcf/scenes/cyberwave.xml`.

```bash
ros2 launch beast_bringup beast.launch.py sim:=true mission:=map
```

To explore and map, use `explore --run --return-home` of [ros2-skill](https://github.com/adityakamath/ros2-skill). If the launch log says `Aborting bringup` (seen on a loaded two-core machine), launch again.

#### Cyberwave

`cyberwave_bridge`, in the [`cyberwave_ros2_utils`](https://github.com/adityakamath/cyberwave_ros2_utils) package (clone it next to this repository), connects this stack to a Cyberwave twin. Run it instead of Cyberwave's UGV driver,
not next to it.

```bash
pip install cyberwave==0.7.6                 # into the Python that runs ROS 2
export CYBERWAVE_API_KEY=...                 # from your Cyberwave profile; keep it out of the repo
export CYBERWAVE_TWIN_UUID=...               # the Beast twin in your environment
ros2 launch beast_bringup beast.launch.py sim:=true mission:=map scene:=cyberwave
ros2 launch cyberwave_ros2_utils cyberwave.launch.py use_sim_time:=true   # in a second terminal
# on the real robot, next to the usual bringup and navigation:
ros2 launch cyberwave_ros2_utils cyberwave.launch.py
```

The bridge takes `stop`, `upload_map`, `map_image` and the movement commands, and Nav2 `goto` goals. It sends
the pose, the laser, the costmaps and the map to Cyberwave. The
[`cyberwave_ros2_utils` README](https://github.com/adityakamath/cyberwave_ros2_utils) describes the chat interface
and the setup.

### Driving

Teleoperation uses a Steam Deck as a generic joystick, running its own `joy_node` (`ros2 run joy joy_node`, same `ROS_DOMAIN_ID`); nothing is started for it on the Beast. Hold L1 and use the left stick for speed and the right stick for turning. The full button map is in the [`beast_control` README](beast_control/README.md#teleoperation).

### Running with a namespace

```bash
ros2 launch beast_bringup beast.launch.py namespace:=robot1
```

Every node and topic moves under `/robot1/` (`/robot1/robot_description`, `/robot1/joint_states`, ...) and every TF frame gets a `robot1/` prefix (`robot1/base_footprint`, `robot1/laser_frame`, ...). All robots share the one global `/tf`, so units on the same network no longer collide. Leave `namespace` empty (the default) and nothing changes: same names, same frames.

## Development

| To do this | Look here |
|------------|-----------|
| Change the launch or add a launch argument | `beast_bringup/launch/beast.launch.py` (includes `beast_control/launch/control.launch.py`, `beast_navigation/launch/ekf.launch.py` and `beast_bringup/launch/laser.launch.py`) |
| Change the teleoperation buttons or the velocity path | `beast_control/config/base_teleop.yaml`, `twist_switch.yaml` and `beast_control/launch/` |
| Change SLAM, Nav2 or the EKF | `beast_navigation/config/` and `beast_navigation/launch/` |
| Change the ESP32 interface | `beast_control/beast_control/esp32_node.py` and `beast_control/config/esp32.yaml` |
| Change the simulation | `beast_mujoco/beast_mujoco/` and `beast_mujoco/config/mujoco.yaml`; regenerate `mjcf/beast_base.xml` (below) |
| Change the robot model | `beast_description/urdf/` (`base.urdf.xacro`, `base.module.xacro`, the per-sensor `*.module.xacro` files, `base.common.xacro`) |
| Move or re-orient a sensor (LiDAR, camera, pan-tilt, Raspberry Pi 5, IMU) | the offsets in `beast_description/urdf/base.common.xacro`, then regenerate (below) |

After editing the URDF, regenerate the pre-built files:

```bash
python3 beast_description/test/test_urdf_xacro.py --write       # urdf/base.urdf and urdf/base_lidar_camera.urdf
(cd beast_mujoco && python3 -m beast_mujoco.build_mujoco_models)  # mjcf/beast_base.xml
```

Run the tests from a built and sourced workspace, from the workspace root, after `pip install -r src/ugv_beast_ros2/requirements-dev.txt` (lint with `ruff check .`):

```bash
pytest src/ugv_beast_ros2/{beast_description,beast_control,beast_mujoco,beast_navigation,beast_bringup}/test
```

## License

Apache License 2.0 - See [LICENSE](LICENSE) file.
