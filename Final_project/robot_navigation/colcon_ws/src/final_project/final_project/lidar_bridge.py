"""Convert a complete PCB LiDAR sweep into a ROS 2 LaserScan."""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import UInt16MultiArray


class LidarBridge(Node):
    def __init__(self):
        super().__init__('lidar_bridge')
        self.front_bin = self.declare_parameter('lidar_front_bin', 90).value
        self.range_min = self.declare_parameter('range_min_m', 0.05).value
        self.range_max = self.declare_parameter('range_max_m', 8.0).value
        if not 0 <= self.front_bin < 180 or not 0 < self.range_min < self.range_max:
            raise ValueError('Invalid LiDAR front bin or range limits')
        self.last_scan = None
        self.publisher = self.create_publisher(LaserScan, 'scan', 10)
        self.subscription = self.create_subscription(
            UInt16MultiArray, 'hardware/scan_mm', self.publish_scan, qos_profile_sensor_data,
        )

    def publish_scan(self, message):
        bins = len(message.data)
        if bins != 180:
            return

        now = self.get_clock().now()
        scan = LaserScan()
        scan.header.frame_id = 'base_scan'
        scan.header.stamp = now.to_msg()
        scan.angle_min = -math.pi
        scan.angle_increment = math.tau / bins
        scan.angle_max = scan.angle_min + (bins - 1) * scan.angle_increment
        scan.range_min = self.range_min
        scan.range_max = self.range_max
        if self.last_scan is not None:
            scan.scan_time = max(0.0, (now - self.last_scan).nanoseconds * 1e-9)
        self.last_scan = now

        # The sensor's clockwise bearings run opposite to ROS scan bearings.
        # Missing readings remain unknown, rather than clearing an obstacle ray.
        ranges = []
        for index in range(bins):
            raw_bin = (self.front_bin + bins // 2 - index) % bins
            distance = message.data[raw_bin] / 1000.0
            ranges.append(distance if self.range_min <= distance <= self.range_max else math.nan)
        scan.ranges = ranges
        self.publisher.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = LidarBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
