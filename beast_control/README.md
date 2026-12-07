# Beast Control

Control for the Beast: `esp32_node`, the interface to the ESP32 control board (drive commands in; IMU, wheel odometry and battery out; no `ros2_control`), the URDF for the selected hardware profile and the joint states that put every frame in TF.

## Contents

| Path | Purpose |
|------|---------|
| `beast_control/esp32_node.py` | The node that talks to the ESP32 control board over a serial port |
| `config/esp32.yaml` | Serial port, track width, command timeout, battery levels, pan-tilt limits |
| `beast_control/twist_switch_node.py` | Forwards teleop or Nav2 velocity commands, whichever is selected, to the safety path |
| `beast_control/bool_toggle_node.py` | Turns joystick button presses into on/off toggles for the emergency stop, the twist switch and the waypoint patrol |
| `beast_control/collision_toggle_node.py` | Disables the collision monitor's predictive stop while a button is held |
| `beast_control/control_support_node.py` | Runs the three nodes above in one process |
| `config/base_teleop.yaml` | The `joy_teleop` mapping for the Steam Deck |
| `config/toggles.yaml`, `twist_switch.yaml`, `collision_toggle.yaml` | Settings of the three support nodes |
| `launch/control.launch.py` | `esp32_node`, the support nodes, teleop, `robot_state_publisher` with the URDF from `beast_description`, and `joint_state_publisher` |
| `launch/teleop.launch.py` | `joy_teleop`, reading `/joy` from the Steam Deck |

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
| `use_sim_time` | `false` | Use `/clock` instead of system time |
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

## Teleoperation

Teleoperation uses a **Steam Deck** as a generic joystick (not through Steam Input), as in `lekiwi_ros2`. The Deck runs its own `joy_node` (`ros2 run joy joy_node`, same `ROS_DOMAIN_ID`), so none is started here; `joy_teleop` reads its `/joy`. Hold L1 (the deadman button) and use the sticks:

| Control | Action |
|---------|--------|
| Left stick, vertical | Forward and back, up to 0.5 m/s |
| Right stick, horizontal | Turn, up to 1.0 rad/s |
| L1 (held) | Deadman: no motion without it |
| R1 (held) | Disable the collision monitor's predictive stop |
| B | Emergency stop on/off (`esp32_node` stops the tracks and ignores `cmd_vel`) |
| X | Switch between teleop and Nav2 |
| A | Start or pause the waypoint patrol |
| Y | Record a waypoint |
| Settings | Clear the waypoints |
| Right joystick button | Send the Nav2 target as a goal |
| Screenshot | Save the map |

The limits are Waveshare's (0.5 m/s, 1.0 rad/s); Waveshare's gear buttons are not carried over. The tracks cannot move sideways, so there is no strafe axis (the left stick's horizontal axis is unused). For another gamepad, run `ros2 topic echo /joy`, note which axis or button each control changes, and edit `config/base_teleop.yaml`.

## Velocity path

Commands pass through the same chain as in `lekiwi_ros2`:

```mermaid
flowchart LR
    J["joy_teleop"] -->|"/cmd_vel_teleop"| TS["twist_switch_node"]
    N["Nav2 velocity smoother"] -->|"/cmd_vel_smoothed"| TS
    TS -->|"/cmd_vel_presafety"| CM["collision monitor<br/>(beast_navigation)"]
    CM -->|"/cmd_vel"| ES["esp32_node"]
```

Without a LiDAR there is no collision monitor, so the twist switch publishes `/cmd_vel` directly. The emergency stop sits in `esp32_node` itself, so it holds whatever feeds `/cmd_vel`.

## How it works

The launch file expands `beast_description/urdf/base.urdf.xacro` with the hardware profile into `robot_description`, and gives it to `robot_state_publisher` together with `frame_prefix`. `joint_state_publisher` publishes zero joint states, so the wheel and pan-tilt frames appear in TF. `esp32_node` gets its frame names from `frame_prefix`.

## Tests

```bash
pytest test -q
```
