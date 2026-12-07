# Beast Navigation

Localization for the Beast: a `robot_localization` EKF that fuses the wheel odometry with the gyro and publishes `odom` → `base_footprint`. Nav2 and SLAM are not implemented yet.

## Contents

| Path | Purpose |
|------|---------|
| `launch/ekf.launch.py` | Starts `ekf_node` (a lifecycle node, autostarted) with the config for the selected `fusion_mode` |
| `config/robot_localization/ekf.yaml` | `base`: wheel odometry velocities and the gyro yaw rate |
| `config/robot_localization/ekf_odom.yaml` | `odom`: wheel odometry only, without the IMU |
| `maps/` | Saved maps (empty) |

## Requirements

ROS 2 Lyrical with `robot_localization`.

## Running

`beast_bringup` normally includes this launch file. To run it on its own, with `beast_control`'s `esp32_node` running:

```bash
ros2 launch beast_navigation ekf.launch.py fusion_mode:=base
```

### Launch arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `fusion_mode` | `base` | `base` (wheel odometry + gyro) or `odom` (wheel odometry only) |
| `use_sim_time` | `false` | Use the simulation clock |
| `frame_prefix` | `""` | TF frame prefix, e.g. `robot1/`; `beast_bringup` sets it from `namespace` |

## How it works

`esp32_node` publishes `odom` (integrated from the track encoders) and `imu/data_raw` (accelerometer and gyro, without an orientation). The EKF fuses the forward and yaw velocities from the wheels, which slip when the tracks turn, with the gyro's yaw rate, and publishes `odometry/filtered` and the `odom` → `base_footprint` transform. `beast_bringup` therefore turns off the transform in `esp32_node`. `odom` mode fuses the wheel pose instead and ignores the IMU; use it when `imu` is `false` in the hardware profile.

The process noise values are the ones from `lekiwi_ros2` and have not been tuned on the Beast.

## Tests

```bash
pytest test -q
```
