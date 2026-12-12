import rclpy
from rclpy.node import Node
from custom_interfaces.srv import MoveRobot
import math


class MoveRobotServer(Node):
    def __init__(self):
        super().__init__('srv_server')

        self.srv = self.create_service(MoveRobot, '/move_robot', self.srv_callback)
        self.get_logger().info('Srv Server Ready.')

    def srv_callback(self, request, response):
        response.result_pose.x = request.current_pose.x + request.current_pose.distance * math.cos(math.radians(request.current_pose.theta))
        response.result_pose.y = request.current_pose.y + request.current_pose.distance * math.sin(math.radians(request.current_pose.theta))
        response.result_pose.theta = request.current_pose.theta
        
        self.get_logger().info(f'Incoming request\nx: {response.current_pose.x}, y: {request.current_pose.y}, theta: {request.current_pose.theta}')
        self.get_logger().info(f'Sending back response\nx: {response.result_pose.x}, y: {request.result_pose.y}, theta: {request.result_pose.theta}')
        
        return response


def main():
    rclpy.init()
    node = MoveRobotServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
