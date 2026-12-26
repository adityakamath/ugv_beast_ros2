#!/usr/bin/env python3
"""
sim_node - the MuJoCo Beast in place of esp32_node and the LiDAR driver.

Publishes /clock, scan, odom, imu/data_raw and sim/ground_truth; subscribes cmd_vel
(TwistStamped). Odometry and gyro are deliberately imperfect (track slip, noise, bias) so that
the EKF and SLAM have something to correct. The values are guesses, not measurements.

Parameters:
    scene             scene name or MJCF path (cyberwave)
    hardware_config   hardware profile YAML
    real_time_factor  simulated seconds per wall second (1.0)
    cmd_timeout       stop after this long without cmd_vel, in s (0.5)
    odom_scale        track distance reported per metre driven (1.03)
    odom_yaw_scale    track heading change reported per radian turned (1.25, skid steering)
    gyro_bias         rad/s (0.002)
    range_noise       LiDAR noise standard deviation in m (0.01)
    camera            publish camera/image_raw from the front camera, while something subscribes (true)
    camera_rate       Hz (5.0)
    camera_width, camera_height   pixels (320, 240)
"""
import math
import os
import queue
import tempfile
import threading
import time

os.environ.setdefault("MUJOCO_GL", "egl")   # headless rendering; must be set before mujoco loads
import mujoco  # noqa: E402
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, LaserScan

from beast_mujoco.build_mujoco_models import build_spec, settings
from cyberwave_ros2_utils.cyberwave_scene import CyberwaveRoom, VARIABLES
from beast_mujoco.camera import CameraRenderer
from beast_mujoco.simulation import Simulation

TICK = 0.02        # s of simulated time per publish of odom and imu
SCAN_EVERY = 5     # ticks, 10 Hz like the LD19


class SimNode(Node):
    def __init__(self):
        super().__init__('sim_node')
        for name, value in (('scene', 'cyberwave'), ('hardware_config', ''), ('real_time_factor', 1.0),
                            ('cmd_timeout', 0.5), ('odom_scale', 1.03), ('odom_yaw_scale', 1.25),
                            ('gyro_bias', 0.002), ('range_noise', 0.01),
                            ('live_scene', True), ('scene_period', 3.0),
                            ('camera', True), ('camera_rate', 5.0), ('camera_width', 320), ('camera_height', 240)):
            self.declare_parameter(name, value)
        value = self.value
        self.room, self.room_xml = self.open_room()
        self.next_sim = None
        self.sim = self.load(self.room_xml)
        self.sim.reset()
        if self.sim.scan() is None:
            raise RuntimeError('The simulation needs lidar: true in the hardware profile')
        self.lidar = settings()['lidar']
        self.rng = np.random.default_rng(0)
        self.steps = self.sim.steps_for(TICK)
        self.tick = 0
        self.stamp_ns = 0
        self.last_cmd_ns = None
        self.pose = self.sim.pose()
        self.odom = np.zeros(3)
        self.clock_pub = self.create_publisher(Clock, 'clock', 10)
        self.scan_pub = self.create_publisher(LaserScan, 'scan', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.imu_pub = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.truth_pub = self.create_publisher(PoseStamped, 'sim/ground_truth', 10)
        self.create_subscription(TwistStamped, 'cmd_vel', self.on_cmd, 10)
        self.camera_jobs = queue.Queue(maxsize=1)
        self.camera_every = max(1, round(1.0 / (TICK * value('camera_rate')))) if value('camera') else 0
        self.image_pub = self.create_publisher(Image, 'camera/image_raw', qos_profile_sensor_data)
        if self.camera_every:   # rendering has its own thread: it needs an OpenGL context of its own, and takes 50 ms
            threading.Thread(target=self.camera_loop, daemon=True).start()
        # A wall-clock timer: this node is the source of simulated time
        self.create_timer(TICK / value('real_time_factor'), self.step)
        if self.room is not None:
            threading.Thread(target=self.watch_room, daemon=True).start()

    def camera_loop(self):
        renderer = CameraRenderer(self.value('camera_width'), self.value('camera_height'))
        try:
            while rclpy.ok():
                try:
                    model, data, stamp = self.camera_jobs.get(timeout=0.5)
                except queue.Empty:
                    continue
                try:
                    mujoco.mj_forward(model, data)
                    picture = renderer.render(model, data)
                except Exception as error:
                    self.get_logger().error(f'camera render failed: {str(error).splitlines()[0]}',
                                            throttle_duration_sec=30.0)
                    continue
                if picture is None:
                    continue
                image = Image()
                image.header.stamp, image.header.frame_id = stamp, 'front_camera_optical_frame'
                image.height, image.width, image.encoding = picture.shape[0], picture.shape[1], 'rgb8'
                image.step = picture.shape[1] * 3
                image.data = picture.tobytes()
                self.image_pub.publish(image)
        finally:
            renderer.close()

    def queue_frame(self, stamp):
        """Hand a copy of the state to the camera thread, unless it is still busy."""
        if self.camera_jobs.full():
            return
        data = mujoco.MjData(self.sim.model)
        mujoco.mj_copyData(data, self.sim.model, self.sim.data)
        self.camera_jobs.put_nowait((self.sim.model, data, stamp))

    def open_room(self):
        """(room, its MJCF) when the scene follows Cyberwave, else (None, None) for the bundled file."""
        if self.value('scene') != 'cyberwave' or not self.value('live_scene'):
            return None, None
        missing = [name for name in VARIABLES if not os.environ.get(name)]
        if missing:
            self.get_logger().warning(f'bundled cyberwave scene, not live: {", ".join(missing)} not set')
            return None, None
        try:
            room = CyberwaveRoom()
            xml = room.xml()
        except Exception as error:
            self.get_logger().error(f'bundled cyberwave scene, not live: {str(error).splitlines()[0]}')
            return None, None
        self.get_logger().info('scene loaded from Cyberwave; edits there are applied while running')
        return room, xml

    def load(self, xml):
        scene = self.value('scene')
        with tempfile.TemporaryDirectory() as folder:
            if xml is not None:
                scene = os.path.join(folder, 'live_room.xml')
                with open(scene, 'w') as file:
                    file.write(xml)
            spec = build_spec(scene, hardware_config=self.value('hardware_config') or None)
            return Simulation(spec.compile())

    def watch_room(self):
        """Background thread: compile a new world when the room changes; step() swaps it in."""
        while rclpy.ok():
            time.sleep(self.value('scene_period'))
            try:
                xml = self.room.xml()
                if xml != self.room_xml:
                    self.next_sim = self.load(xml)
                    self.room_xml = xml
            except Exception as error:
                self.get_logger().warning(f'room not updated: {str(error).splitlines()[0]}',
                                          throttle_duration_sec=30.0)

    def swap_world(self):
        """The new world with the robot exactly where, and as fast as, it was."""
        new, self.next_sim = self.next_sim, None
        new.reset(settle_seconds=0.0)
        new.data.qpos[:] = self.sim.data.qpos
        new.data.qvel[:] = self.sim.data.qvel
        new.body_command = self.sim.body_command.copy()
        new.step(0)
        self.sim = new
        self.get_logger().info('room changed in Cyberwave: scene reloaded')

    def value(self, name):
        return self.get_parameter(name).value

    def on_cmd(self, message):
        self.sim.command([message.twist.linear.x, message.twist.angular.z])
        self.last_cmd_ns = self.stamp_ns

    def step(self):
        value = self.value
        if self.next_sim is not None:
            self.swap_world()
        if self.last_cmd_ns is None or self.stamp_ns - self.last_cmd_ns > value('cmd_timeout') * 1e9:
            self.sim.stop()
        self.sim.step(self.steps)
        self.tick += 1
        self.stamp_ns += int(round(TICK * 1e9))
        stamp = rclpy.time.Time(nanoseconds=self.stamp_ns).to_msg()
        self.clock_pub.publish(Clock(clock=stamp))

        # What actually happened, in the body frame
        pose = self.sim.pose()
        dx, dy = pose[:2] - self.pose[:2]
        turned = math.remainder(pose[2] - self.pose[2], 2 * math.pi)
        forward = dx * math.cos(self.pose[2]) + dy * math.sin(self.pose[2])
        self.pose = pose
        # What the track encoders would say
        distance = forward * value('odom_scale') * (1 + self.rng.normal(0, 0.02))
        d_yaw = turned * value('odom_yaw_scale') * (1 + self.rng.normal(0, 0.05))
        self.odom[0] += distance * math.cos(self.odom[2] + d_yaw / 2)
        self.odom[1] += distance * math.sin(self.odom[2] + d_yaw / 2)
        self.odom[2] += d_yaw

        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_footprint'
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.odom[:2].tolist()
        odom.pose.pose.orientation.z = math.sin(self.odom[2] / 2)
        odom.pose.pose.orientation.w = math.cos(self.odom[2] / 2)
        odom.twist.twist.linear.x = distance / TICK
        odom.twist.twist.angular.z = d_yaw / TICK
        for index, covariance in ((0, 1e-3), (7, 1e-3), (14, 1e6), (21, 1e6), (28, 1e6), (35, 1e-2)):
            odom.pose.covariance[index] = odom.twist.covariance[index] = covariance
        self.odom_pub.publish(odom)

        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, 'base_imu_link'
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity.z = turned / TICK + value('gyro_bias') + self.rng.normal(0, 0.005)
        imu.angular_velocity_covariance[8] = 1e-4
        imu.linear_acceleration.z = 9.81
        self.imu_pub.publish(imu)

        truth = PoseStamped()
        truth.header.stamp, truth.header.frame_id = stamp, 'sim_world'
        truth.pose.position.x, truth.pose.position.y = float(pose[0]), float(pose[1])
        truth.pose.orientation.z = math.sin(pose[2] / 2)
        truth.pose.orientation.w = math.cos(pose[2] / 2)
        self.truth_pub.publish(truth)

        if self.camera_every and self.tick % self.camera_every == 0 and self.image_pub.get_subscription_count():
            self.queue_frame(stamp)

        if self.tick % SCAN_EVERY == 0:
            ranges = self.sim.scan()
            ranges = ranges + self.rng.normal(0, value('range_noise'), ranges.shape)  # inf stays inf
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = stamp, 'laser_frame'
            scan.angle_min = 0.0
            scan.angle_increment = 2 * math.pi / len(ranges)
            scan.angle_max = scan.angle_increment * (len(ranges) - 1)
            scan.scan_time = TICK * SCAN_EVERY
            scan.range_min = float(self.lidar['min_range'])
            scan.range_max = float(self.lidar['max_range'])
            scan.ranges = ranges.astype(np.float32).tolist()
            self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = SimNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
