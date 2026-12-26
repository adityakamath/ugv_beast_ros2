#!/usr/bin/env python3
"""Remove the gyro bias: imu/data_raw + wheel odom -> imu/data, for the EKF.

A gyro offset turns the EKF heading while the robot stands still; SLAM cannot correct that until the robot moves.
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

STILL_V, STILL_W = 0.005, 0.01  # m/s, rad/s reported by the wheels
SETTLE_S = 0.5      # wheels still this long before the gyro is trusted to read its bias
MAX_BIAS = 0.15     # rad/s; a larger reading means the body really turns
GAIN = 0.02         # of each still sample


class GyroBias:
    """The bias estimate and the zero-velocity update, without ROS."""

    def __init__(self):
        self.bias, self.still_since, self.samples = 0.0, None, 0

    def wheels(self, v, w, now):
        if abs(v) > STILL_V or abs(w) > STILL_W:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now

    def correct(self, rate, now):
        """The yaw rate to fuse."""
        if self.still_since is None or now - self.still_since < SETTLE_S or abs(rate - self.bias) > MAX_BIAS:
            return rate - self.bias
        self.samples += 1
        self.bias += max(GAIN, 1.0 / self.samples) * (rate - self.bias)
        return 0.0


class GyroBiasNode(Node):
    def __init__(self):
        super().__init__('gyro_bias_node')
        self.filter = GyroBias()
        self.pub = self.create_publisher(Imu, 'imu/data', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(Imu, 'imu/data_raw', self.on_imu, 10)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        self.filter.wheels(msg.twist.twist.linear.x, msg.twist.twist.angular.z, self.now())

    def on_imu(self, msg):
        msg.angular_velocity.z = self.filter.correct(msg.angular_velocity.z, self.now())
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GyroBiasNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
