# Beast Control

Control for the Beast: `esp32_node`, the interface to the ESP32 control board (drive commands in; IMU, wheel odometry and battery out; no `ros2_control`), the URDF for the selected hardware profile and the joint states that put every frame in TF.

## Contents

| Path | Purpose |
|------|---------|
| `beast_control/esp32_node.py` | The node that talks to the ESP32 control board over a serial port |
| `config/esp32.yaml` | Serial port, track width, command timeout, battery levels, pan-tilt limits |
| `launch/control.launch.py` | `esp32_node`, `robot_state_publisher` with the URDF from `beast_description`, and `joint_state_publisher` |

## Requirements

ROS 2 Lyrical with `xacro`, `robot_state_publisher`, `joint_state_publisher` and `python3-serial`. The Raspberry Pi's UART must be enabled and free of the serial console, and the user must be in the `dialout` group.

## Running

`beast_bringup` normally includes this launch file. To run it on its own:

```bash
ros2 launch beast_control control.launch.py
```

### Launch arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `hardware_config` | `beast_bringup/config/hardware.yaml` | Hardware profile passed to Xacro |
| `enable_odom_tf` | `true` | Broadcast `odom` → `base_footprint` from the wheel odometry; `beast_bringup` turns it off because the EKF publishes it |
| `frame_prefix` | `""` | TF frame prefix, e.g. `robot1/`; `beast_bringup` sets it from `namespace` |

## ESP32 node

The board takes one JSON object per line over `/dev/ttyAMA0` at 115200 baud and streams `T=1001` feedback frames (IMU, wheel distances, battery voltage). The protocol is the one Waveshare's `ugv_ws` uses.

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `cmd_vel` | `geometry_msgs/TwistStamped` | in | `linear.x` m/s and `angular.z` rad/s for the tracks |
| `pan_tilt/command` | `sensor_msgs/JointState` | in | Pan and tilt in rad, looked up by joint name; sent to the board in degrees, clamped to the limits |
| `led_ctrl` | `std_msgs/Float32MultiArray` | in | `[IO4, IO5]` LED levels |
| `imu/data_raw` | `sensor_msgs/Imu` | out | Accelerometer and gyro, without an orientation |
| `imu/mag` | `sensor_msgs/MagneticField` | out | Magnetometer, in tesla |
| `battery_state` | `sensor_msgs/BatteryState` | out | Pack voltage |
| `odom` | `nav_msgs/Odometry` | out | Dead reckoning from the track encoders |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | out | Port and feedback state; battery level (warn below 10 V, error below 9 V) |

The tracks stop when no `cmd_vel` arrives for `cmd_timeout` seconds and when the node shuts down. If the port cannot be opened or is lost, the node keeps retrying every second.

Differences from Waveshare's nodes: one node owns the port instead of two, the port and speed are parameters, feedback is read in its own thread, odometry is integrated here with a `track_width` parameter, and `cmd_vel` is `TwistStamped`. The minimum turning speed Waveshare applies to in-place turns is the `min_angular_velocity` parameter, off by default.

## How it works

The launch file expands `beast_description/urdf/base.urdf.xacro` with the hardware profile into `robot_description`, and gives it to `robot_state_publisher` together with `frame_prefix`. `joint_state_publisher` publishes zero joint states, so the wheel and pan-tilt frames appear in TF. `esp32_node` gets its frame names from `frame_prefix`.

## Tests

```bash
pytest test -q
```
