import rclpy
import rclpy.time
import tf2_ros
import tf2_geometry_msgs
from rclpy.node import Node
from geometry_msgs.msg import PointStamped
import math
from sensor_msgs.msg import LaserScan


class TFRidarListener(Node):
    def __init__(self):
        super().__init__('tf_listener')
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def scan_callback(self, scan: LaserScan):
        for i in range(len(scan.ranges)):
            distance = scan.ranges[i]

            if not math.isfinite(distance):
                continue

            angle = scan.angle_min + i * scan.angle_increment

            x = distance * math.cos(angle)
            y = distance * math.sin(angle)
            z = 0.0
            self.lookup_tf(x, y, z)

    def lookup_tf(self, x, y, z):
        point = PointStamped()
        point.header.frame_id = 'hello_laser'
        point.header.stamp = rclpy.time.Time().to_msg()

        point.point.x = x
        point.point.y = y
        point.point.z = z

        try:
            transformed = self.tf_buffer.transform(point, 'hello_base_link')
            self.get_logger().info(f"TF point: x={transformed.point.x:.2f}, y={transformed.point.y:.2f}, z={transformed.point.z:.2f}")
        except Exception as e:
            self.get_logger().warn(f"TF not ready: {e}")


def main():
    rclpy.init()
    node = TFRidarListener()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
