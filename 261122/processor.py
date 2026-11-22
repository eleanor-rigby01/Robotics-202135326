import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import time

class LocationProcessor(Node):
    def __init__(self):
        super().__init__('listener')
        self.subscription_ = self.create_subscription(String, '/demo_topic', self.callback, 10)
        self.subscription_
        my_loc = [0,0]
        if msg.data == 'w':
            my_loc[1] += 1
        elif msg.data == 'a':
            my_loc[0] -= 1
        elif msg.data == 's':
            my_loc[1] -= 1
        elif msg.data == 'd':
            my_loc[0] += 1
        msg = Int32MultiArray[]
        msg.data = my_loc
        self.publisher_.publish(msg)

    def callback(self, msg):
        





    def publish_message(self):
        elapsed = int(time.time() - self.start_time)
        msg = String()
        msg.data = input("enter (w,a,s,d)")        
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing: "{msg.data}"')

def main():
    rclpy.init()
    node = LocationProcessor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
