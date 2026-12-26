# Beast Navigation

Navigation for the Beast: sensor fusion, mapping, localization, path planning and patrol. It runs [robot_localization](https://github.com/cra-ros-pkg/robot_localization) for the odometry, [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) or AMCL for the map, and [Nav2](https://docs.nav2.org/) for planning and control, plus a service-driven waypoint patrol, a map saver and an editable [Nav2 target](#nav2-target-tracker). The configuration is that of `lekiwi_ros2`, changed for a differential drive: two tracks cannot move sideways.

## Contents

| Path | Purpose |
|------|---------|
| `launch/navigation.launch.py` | The entry point: forwards the shared arguments to the three launch files below |
| `launch/ekf.launch.py` | The EKF that publishes `odom -> base_footprint` and `/odometry/filtered` |
| `launch/slam.launch.py` | slam_toolbox (mapping or localization), or a map server with AMCL |
| `launch/nav2.launch.py` | The Nav2 nodes, the waypoint nodes and the zone-filter mask servers |
| `config/robot_localization/` | EKF settings, one file per fusion mode |
| `config/nav2/` | Nav2 (`nav2.yaml`), AMCL, slam_toolbox, map saver, waypoint recorder and Nav2 target settings |
| `beast_navigation/` | `map_saver_node`, `waypoint_recorder_node` and `nav2_target_node` |
| `velocity_overrides` in `launch/nav2.launch.py` | Derives the Nav2 speed limits (MPPI, behavior server, velocity smoother) from the joystick axis scales in `beast_control`'s `base_teleop.yaml`, so teleop and Nav2 share one set of numbers |
| `beast_navigation/util_tf_on_demand.py` | `lookup_transform()`: one `map` <- `base_footprint` lookup through a short-lived TF listener, used by the map saver and waypoint recorder |
| `maps/` | Saved maps, one folder each (not committed) |

## Requirements

ROS 2 Lyrical with `navigation2`, `nav2_bringup`, `slam_toolbox` and `robot_localization`, and Pillow (`python3-pil`) for the map saver. Full navigation expects `/scan` from the LiDAR, `odom` and `imu/data_raw` from `beast_control`'s `esp32_node`, and sends velocity commands through `beast_control`'s twist switch and collision monitor path.

## Running

`beast_bringup` starts full navigation when the profile has a LiDAR, and only the EKF when `lidar: false`. The default EKF fuses wheel odometry velocities and the gyro; with `imu: false` set `fusion_mode:=odom`. [`hardware.yaml`](../beast_bringup/config/hardware.yaml) selects the fitted assemblies.

To run full navigation on its own:

```bash
ros2 launch beast_navigation navigation.launch.py mission:=map                      # map the room with SLAM
ros2 launch beast_navigation navigation.launch.py mission:=amcl map_name:=kitchen   # localize on a saved map
ros2 launch beast_navigation navigation.launch.py mission:=slam map_name:=kitchen   # localize, and keep extending the map
```

### Launch arguments

| Argument | Default | Meaning |
|----------|---------|---------|
| `fusion_mode` | `base` | `base`: wheel odometry velocities and the gyro; `odom`: wheel odometry only (needed without an IMU) |
| `mission` | `""` | `map`: map from scratch; `slam`: localize with slam_toolbox on a saved map; `amcl`: localize with AMCL on a saved map. Empty maps from scratch, or uses AMCL if `map_name` is set |
| `map_name` | `""` | Folder under `maps/`; also loads that map's zone masks |
| `wp_loops` | `0` | Waypoint patrol passes per start: `0` loops forever, `N>0` runs `N` passes |
| `use_composition` | `false` | Load the Nav2 nodes into one container instead of one process each |
| `diagnostics` | `false` | Publish the patrol status on `/diagnostics` |
| `frame_prefix` | `""` | TF frame prefix, e.g. `robot1/` |
| `use_sim_time` | `false` | Use `/clock` instead of system time |

`nav2.launch.py` also takes `params_file` (default `config/nav2/nav2.yaml`), `autostart` and `log_level`.

## Configuration

| File | What it sets |
|------|--------------|
| `config/nav2/nav2.yaml` | Controller (MPPI, `DiffDrive` motion model), planner (SmacPlanner2D), recoveries, costmaps and inflation, the velocity smoother and the collision monitor |
| `config/nav2/slam_toolbox.yaml`, `amcl.yaml` | Mapping and localization (AMCL uses the differential motion model) |
| `config/nav2/waypoint_recorder.yaml` | Patrol loops and how often a failing waypoint is retried before it is dropped |
| `config/nav2/map_saver.yaml` | The map saver's timeout |
| `config/nav2/nav2_target.yaml` | The Nav2 target's frames, publish rate, command timeout, motion scales and marker |
| `config/robot_localization/ekf*.yaml` | Which measurements the EKF fuses in each `fusion_mode` |

**Speed limits.** The joystick axis scales in `beast_control/config/base_teleop.yaml` (0.5 m/s and 1.0 rad/s, Waveshare's own limits) set the speed limits. `nav2.launch.py` overrides the MPPI, behavior-server rotation and velocity smoother limits with them after loading `params_file`. The sideways entries of the smoother's `[x, y, yaw]` limits are zero. The spin speed in `nav2.yaml` (`behavior_server.max_rotational_vel`, 0.4 rad/s) is lowered below the yaw limit because a spin stops late by about its speed times 0.25 s; that figure was measured on LeKiwi, not on the Beast.

**Not tuned on the robot.** The accelerations (1.0 m/s², 2.0 rad/s²), the MPPI weights, the EKF process noise and the inflation radii are LeKiwi's, adapted for the tracks; none has been run on the Beast. No acceleration limit is configured on the ESP32 side by this repository.

**Driving style.** MPPI uses the `DiffDrive` motion model: it cannot strafe, so it turns to follow the path and prefers to drive forward (`PathAngleCritic` and `PreferForwardCritic`). The planner arrives facing the path's final direction (`use_final_approach_orientation`).

**Footprint.** The costmaps use a robot radius of 0.16 m, just above the base mesh's circumscribed radius (0.155 m). The base is only 0.196 m wide, so a polygon footprint would let it through narrower gaps; that has not been tried.

**Update rates.** The EKF runs at 30 Hz, the Nav2 controller at 10 Hz, the behavior server and waypoint follower at 20 Hz, and `nav2_target_node` at 15 Hz.

### Maps and zones

Saving a map (the `/save_map` service, bound to the Back button) writes a timestamped folder under `maps/` with the map, the SLAM pose graph, the robot's pose for localization start-up, and a `filters/` folder with placeholder masks. Use the folder name as `map_name`. No-go and speed-limited zones are the images `filters/keepout_mask.pgm` and `speed_mask.pgm`, which start as no-op placeholders; edit them to add zones. Maps are not committed to the repository.

## How it works

```mermaid
flowchart LR
    W["wheel odometry<br/>/odom"] --> EKF["EKF<br/>robot_localization"]
    I["gyro<br/>/imu/data_raw"] --> GB["gyro_bias_node<br/>removes the bias"] -->|"/imu/data"| EKF
    EKF -->|"odom -> base_footprint TF<br/>/odometry/filtered"| N2["Nav2<br/>planner, MPPI, velocity smoother"]
    L["LiDAR /scan"] --> SL["slam_toolbox or AMCL"]
    SL -->|"map -> odom TF"| N2
    L --> N2
    N2 -->|"/cmd_vel_smoothed"| SAFE["twist switch, then collision monitor<br/>(beast_control)"]
    SAFE -->|"/cmd_vel"| ES["esp32_node"]
```

Which of slam_toolbox and AMCL runs follows from `mission` and `map_name`: an empty `mission` maps from scratch, or uses AMCL if `map_name` is set; `slam` and `amcl` need a saved map under `map_name`, or the launch stops before anything starts.

With the default profile the EKF fuses the wheel velocities and the gyro yaw rate into `/odometry/filtered`. The raw IMU has no orientation, and the tracks slip when turning, so the EKF does not fuse wheel position or yaw. `odom` mode fuses the wheel pose instead and ignores the IMU.

The waypoint patrol is driven by three `SetBool` services, bound to joystick buttons in `beast_control`:

| Service | What it does |
|---------|--------------|
| `/record_waypoint` | Records the robot's current pose as the next waypoint; while patrolling, it joins at the start of the next loop |
| `/waypoint_follow` | `true` starts or resumes the patrol (looping per `wp_loops`), `false` pauses it |
| `/reset_waypoints` | Cancels the patrol and clears all waypoints |

Stopping keeps the waypoints and the position; `/reset_waypoints` forgets both. A goal sent from RViz or Foxglove during a patrol is treated as a detour, and the patrol resumes afterwards. A waypoint that fails repeatedly is dropped. With `diagnostics:=true`, the patrol's progress is published on `/diagnostics`.

## Nav2 target tracker

`nav2_target_node` shows and edits a planar target, and sends it to Nav2 as a goal. It starts with `nav2.launch.py`, inherits `use_sim_time` and the log level, and is configured in `config/nav2/nav2_target.yaml`. To see it, display `nav2_target_marker` as a Marker in Foxglove/RViz and enable TF axes for `nav2_target`.

**Teleop mode.** The target is attached to the robot (`base_footprint -> nav2_target`, identity).

**Nav2 mode.** On the switch to Nav2 the node converts the target to a map pose once and publishes `map -> nav2_target`. It then edits the target from `/cmd_vel_teleop`: forward/back moves it along its heading and the turn axis rotates it, at 0.8× and 1.6× the teleop limits (0.4 m/s and 1.6 rad/s). The Beast has no sideways teleop axis, so the target cannot be moved sideways directly; turn it first. Commands expire after `command_timeout`, and a mode change clears held input.

| Topic | Content |
|-------|---------|
| `nav2_target_marker` | Sphere marker for the target |
| `nav2_target_pose` | The draft pose in its current parent frame (base in teleop, map in Nav2) |
| `nav2_target_status` | `waiting_for_mode`, `teleop_attached`, `waiting_for_map_transform` or `editing` |
| `nav2_target_goal_status` | Goal state: `idle`, `sending`, `active`, `rejected`, `succeeded`, `failed`, `canceled` or `unknown` |
| `nav2_target_submitted_pose` | The last submitted pose |
| `nav2_target_goal_input` | Input: a one-shot `geometry_msgs/PoseStamped` in `map` that is submitted as a goal |
| `nav2_target_goal_input_status` | Whether that input was submitted or rejected |

In Nav2 mode, submit the target with the right stick press (R3), or call the service:

```bash
ros2 service call /nav2_send_goal std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /nav2_target_goal_status
```

Only one goal from this node can be pending or active at a time. If a transport error leaves the outcome unknown, the slot stays reserved: inspect or cancel the goal in Nav2, then call `/nav2_send_goal` with `data: false` to clear it.

## Tests

```bash
pytest test -q
```

The tests check the Nav2, EKF and SLAM configuration (including the speed limits against `beast_control` and the differential-drive settings), the launch arguments, and the nodes.
