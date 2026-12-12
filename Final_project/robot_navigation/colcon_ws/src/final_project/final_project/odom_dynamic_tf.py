"""Convert paired rear encoder counts into odometry for the PCB robot."""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32MultiArray
from tf2_ros import TransformBroadcaster


def counter_delta(current, previous):
    """Return the signed increment across a 32-bit counter rollover."""
    return (current - previous + 2**31) % 2**32 - 2**31


class EncoderOdometry(Node):
    def __init__(self):
        super().__init__('odom_dynamic_tf')
        radius = self.declare_parameter('wheel_radius_m', 0.0325).value
        self.track = self.declare_parameter('track_m', 0.145).value
        counts = self.declare_parameter('counts_per_rev', 8332).value
        self.left_sign = self.declare_parameter('left_sign', 1).value
        self.right_sign = self.declare_parameter('right_sign', 1).value
        if not all(math.isfinite(value) and value > 0 for value in (radius, self.track, counts)):
            raise ValueError('Wheel radius, track and counts per revolution must be positive')
        if self.left_sign not in (-1, 1) or self.right_sign not in (-1, 1):
            raise ValueError('Encoder signs must be 1 or -1')

        self.metres_per_count = math.tau * radius / counts
        self.x = self.y = self.yaw = 0.0
        self.previous = None
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Int32MultiArray, 'hardware/wheel_ticks', self.update_odometry,
            qos_profile_sensor_data,
        )

    def update_odometry(self, message):
        # Publish both wheels together, with MCU boot ID and millisecond counter.
        if len(message.data) != 4:
            return
        boot_id, millis, left, right = message.data
        sample = (boot_id, millis, left, right)
        if self.previous is None or self.previous[0] != boot_id:
            self.previous = sample
            self.publish_pose(0.0, 0.0)
            return

        _, previous_ms, previous_left, previous_right = self.previous
        elapsed = counter_delta(millis, previous_ms) / 1000.0
        if elapsed <= 0.0:
            return
        self.previous = sample

        dl = self.left_sign * counter_delta(left, previous_left) * self.metres_per_count
        dr = self.right_sign * counter_delta(right, previous_right) * self.metres_per_count
        distance = (dl + dr) / 2.0
        rotation = (dr - dl) / self.track

        # Integrate along the arc between encoder samples.
        half_turn = rotation / 2.0
        chord = distance
        if abs(half_turn) > 1e-8:
            chord *= math.sin(half_turn) / half_turn
        self.x += chord * math.cos(self.yaw + half_turn)
        self.y += chord * math.sin(self.yaw + half_turn)
        self.yaw = math.remainder(self.yaw + rotation, math.tau)
        self.publish_pose(distance / elapsed, rotation / elapsed)

    def publish_pose(self, speed, yaw_rate):
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        pose = odom.pose.pose
        pose.position.x = self.x
        pose.position.y = self.y
        pose.orientation.z = math.sin(self.yaw / 2.0)
        pose.orientation.w = math.cos(self.yaw / 2.0)
        odom.twist.twist.linear.x = speed
        odom.twist.twist.angular.z = yaw_rate

        transform = TransformStamped()
        transform.header = odom.header
        transform.child_frame_id = odom.child_frame_id
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation = pose.orientation
        self.tf.sendTransform(transform)
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = EncoderOdometry()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
