"""Gate reverse movement on current, observed clearance behind the PCB robot."""

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class RearGuard(Node):
    def __init__(self):
        super().__init__('rear_guard')
        self.clearance = self.declare_parameter('rear_clearance_m', 0.38).value
        self.scan_timeout = self.declare_parameter('scan_timeout_s', 0.35).value
        if not math.isfinite(self.clearance) or self.clearance <= 0.0:
            raise ValueError('Rear clearance must be positive and finite')
        if not math.isfinite(self.scan_timeout) or self.scan_timeout <= 0.0:
            raise ValueError('Scan timeout must be positive and finite')
        self.rear_clear = False
        self.scan_time = None
        self.command_time = None
        self.command = Twist()
        self.output = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'scan', self.update_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, 'cmd_vel_checked', self.receive_command, 10)
        self.create_timer(0.05, self.forward_command)

    def update_scan(self, scan):
        self.rear_clear = False
        self.scan_time = Time.from_msg(scan.header.stamp)
        if scan.header.frame_id != 'base_scan':
            return

        # Require returns across left, middle and right behind the robot.
        observed = [0, 0, 0]
        sector_width = math.radians(20)
        for index, distance in enumerate(scan.ranges):
            angle = scan.angle_min + index * scan.angle_increment
            offset = math.remainder(angle - math.pi, math.tau)
            if abs(offset) >= sector_width * 1.5 or not math.isfinite(distance):
                continue
            if not scan.range_min <= distance <= scan.range_max:
                continue
            if distance <= self.clearance:
                return
            sector = int((offset + sector_width * 1.5) / sector_width)
            observed[min(sector, 2)] += 1

        self.rear_clear = min(observed) >= 3

    def receive_command(self, command):
        self.command_time = self.get_clock().now()
        self.command = command

    def forward_command(self):
        now = self.get_clock().now()
        result = Twist()
        fresh_command = self.command_time is not None and (
            0 <= (now - self.command_time).nanoseconds < 250_000_000
        )
        fresh_scan = self.scan_time is not None and (
            0 <= (now - self.scan_time).nanoseconds < self.scan_timeout * 1e9
        )
        if fresh_command and fresh_scan:
            speed = self.command.linear.x
            turn = self.command.angular.z
            if math.isfinite(speed) and math.isfinite(turn):
                if speed >= 0.0:
                    result.linear.x = min(0.12, speed)
                    result.angular.z = max(-0.6, min(0.6, turn))
                elif self.rear_clear:
                    result.linear.x = max(-0.05, speed)
        self.output.publish(result)


def main(args=None):
    rclpy.init(args=args)
    node = RearGuard()
    try:
        rclpy.spin(node)
    finally:
        node.output.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()
