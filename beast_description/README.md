# Beast Description

Base URDF and meshes for the Waveshare UGV Beast tracked robot with a Raspberry Pi 5, including the optional LiDAR, front camera, pan-tilt and 3D camera.

## Contents

| Path | Purpose |
|------|---------|
| `urdf/base.urdf.xacro` | The standalone robot: a `base_footprint` root, the base module and the optional sensors |
| `urdf/base.module.xacro` | The base's links and joints as a `beast_base_module` macro: body, Raspberry Pi 5, IMU frame and four track wheels |
| `urdf/ld06.module.xacro`, `front_camera.module.xacro`, `pan_tilt.module.xacro`, `camera_3d.module.xacro` | One macro per optional assembly |
| `urdf/base.common.xacro` | The hardware switches, colours and the mounting offsets of the Pi 5, IMU, wheels, LiDAR, camera and pan-tilt |
| `urdf/base.urdf` | Pre-generated base URDF (no sensors) |
| `urdf/base_lidar_camera.urdf` | Pre-generated base URDF with the LiDAR and the front camera |

## Requirements

ROS 2 with `xacro`.

## Running

There is no launch file here. Expand the xacro yourself, for example to check the model, or let `beast_control` do it at launch. The hardware profile must be passed in:

```bash
cd urdf
xacro base.urdf.xacro hardware_config:=$(ros2 pkg prefix beast_bringup)/share/beast_bringup/config/hardware.yaml
```

The pre-generated `base.urdf` and `base_lidar_camera.urdf` use `../meshes/` paths, so they load without this package installed.

## Configuration

Pass these to `xacro` as `name:=value`. `beast_control` fills them in at launch.

| Argument | Default | Meaning |
|----------|---------|---------|
| `hardware_config` | required | Path to the bringup hardware profile |

The profile switches (`lidar`, `camera`, `camera_3d`, `pan_tilt`, `imu`, `rpi5`) are listed in [`beast_bringup/config/hardware.yaml`](../beast_bringup/config/hardware.yaml); missing keys default to `true` for `lidar`, `camera`, `imu` and `rpi5`, and `false` for `camera_3d` and `pan_tilt`. `camera` cannot be combined with `camera_3d` (same mount) or `pan_tilt` (it carries its own camera); xacro stops with an error.

## Frames

```text
base_footprint
└── base_link
    ├── rpi5_link                       ← Raspberry Pi 5
    ├── base_imu_link                   ← IMU frame, at the base_link origin
    ├── left_up_wheel_link, left_down_wheel_link, right_up_wheel_link, right_down_wheel_link
    ├── laser_link ─ laser_frame        ← LiDAR, x forward
    ├── front_camera_link ─ front_camera_optical_frame   ← camera, x forward / z forward optical
    ├── 3d_camera_link                  ← 3D camera box
    └── pt_base_link ─ pt_link1 ─ pt_link2 ─ pt_camera_link   ← pan-tilt
```

The pan joint `pt_base_link_to_pt_link1` spans ±3.14 rad and the tilt joint `pt_link1_to_pt_link2` spans −0.523 to 1.571 rad; their effort and velocity limits are 0 (unspecified), as in Waveshare's URDF. `base_link` is 21 mm above `base_footprint`, the height of the track underside. The wheels roll about −y, so a positive velocity drives forward. The `base_link` inertia is lumped and covers the Raspberry Pi 5.

## Regenerating the pre-built URDFs

Run from this package directory. The generated files use `../meshes/` paths; runtime Xacro retains `package://` mesh URIs.

```bash
python3 test/test_urdf_xacro.py --write
```

## Tests

```bash
pytest test -q
```

## Configure the robot

Edit [`beast_bringup/config/hardware.yaml`](../beast_bringup/config/hardware.yaml), then launch normally:

```bash
ros2 launch beast_bringup beast.launch.py
```

That file is the single source for robot composition in bringup, control and Xacro.

```yaml
lidar: true
camera: true
camera_3d: false
pan_tilt: false
imu: true
rpi5: true
```

| Setting | Effect |
| --- | --- |
| `lidar` | LD19/LD06/D500 LiDAR and its frames |
| `camera` | Front camera, its mesh and optical frame |
| `camera_3d` | Waveshare 3D camera box |
| `pan_tilt` | Pan-tilt and its camera |
| `imu` | The IMU frame |
| `rpi5` | Raspberry Pi 5 mesh |

## Credits

The body, wheel, LiDAR, pan-tilt and camera meshes and the wheel, pan-tilt and body geometry come from Waveshare's [ugv_ws](https://github.com/waveshareteam/ugv_ws) `ugv_description` package (Apache-2.0). The Raspberry Pi 5 mesh is a simplified board with its main connectors.
