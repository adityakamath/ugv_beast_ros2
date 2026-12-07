# Beast Description

URDF and meshes for the Waveshare UGV Beast tracked robot with a Raspberry Pi 5, plus an optional LiDAR and an optional front camera.

## Contents

| Path | Purpose |
|------|---------|
| `urdf/base.urdf.xacro` | The standalone robot: a `base_footprint` root, the base module and the optional sensors |
| `urdf/base.module.xacro` | The base's links and joints as a `beast_base_module` macro: body, Raspberry Pi 5, IMU frame and four track wheels |
| `urdf/ld06.module.xacro` | Optional LD19/LD06/D500 LiDAR on the top-deck mounting points |
| `urdf/front_camera.module.xacro` | Optional camera on the front mounting points, the camera from the Beast pan-tilt |
| `urdf/pan_tilt.module.xacro` | Optional Waveshare pan-tilt on the top deck, with the camera on its tilt link |
| `urdf/camera_3d.module.xacro` | Optional Waveshare 3D camera box on the front mounting points |
| `urdf/base.common.xacro` | Colours and the mounting offsets of the Pi 5, IMU, wheels, LiDAR and camera |
| `urdf/base.urdf` | Pre-generated base URDF (no sensors) |
| `urdf/base_lidar_camera.urdf` | Pre-generated base URDF with the LiDAR and the camera |
| `launch/display.launch.py` | `robot_state_publisher`, joint state publisher and optional RViz for the model |
| `rviz/view_description.rviz` | RViz configuration for the model |
| `meshes/` | STL meshes |

## Requirements

ROS 2 with `xacro`, `robot_state_publisher`, `joint_state_publisher`, `joint_state_publisher_gui` and `rviz2`.

## Running

There is no launch file here. Expand the xacro yourself, for example to check the model in RViz:

```bash
cd urdf
xacro base.urdf.xacro > beast.urdf                          # base only
xacro base.urdf.xacro lidar:=true camera:=true > beast.urdf # base with LiDAR and camera
```

To view it in RViz with sliders for the pan-tilt joints:

```bash
ros2 launch beast_description display.launch.py pan_tilt:=true use_joint_state_publisher_gui:=true use_rviz:=true
```

The pre-generated `base.urdf` and `base_lidar_camera.urdf` use `../meshes/` paths, so they load without this package installed.

## Configuration

Pass these to `xacro` as `name:=value`.

| Argument | Default | Meaning |
|----------|---------|---------|
| `lidar` | `false` | Add the LiDAR and its `laser_frame` |
| `camera` | `false` | Add the front camera and its optical frame |
| `camera_3d` | `false` | Add Waveshare's 3D camera box on the front mounting points |
| `pan_tilt` | `false` | Add the pan-tilt with its camera |

`camera` cannot be combined with `camera_3d` (same mount) or `pan_tilt` (it carries its own camera); xacro stops with an error. `display.launch.py` takes the same four arguments plus `use_joint_state_publisher_gui` and `use_rviz`.

## Frames

```text
base_footprint
└── base_link
    ├── rpi5_link                       ← Raspberry Pi 5
    ├── base_imu_link                   ← IMU frame, at the base_link origin
    ├── left_up_wheel_link, left_down_wheel_link, right_up_wheel_link, right_down_wheel_link
    ├── laser_link ─ laser_frame        ← LiDAR (lidar:=true), x forward
    ├── front_camera_link ─ front_camera_optical_frame   ← camera (camera:=true), x forward / z forward optical
    ├── 3d_camera_link                  ← 3D camera box (camera_3d:=true)
    └── pt_base_link ─ pt_link1 ─ pt_link2 ─ pt_camera_link   ← pan-tilt (pan_tilt:=true)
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

## Credits

The body, wheel, LiDAR and camera meshes and the wheel and body geometry come from Waveshare's [ugv_ws](https://github.com/waveshareteam/ugv_ws) `ugv_description` package (Apache-2.0). The Raspberry Pi 5 mesh is a simplified board with its main connectors.
