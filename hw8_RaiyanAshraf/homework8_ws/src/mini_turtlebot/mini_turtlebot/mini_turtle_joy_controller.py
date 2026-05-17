import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
import math

class MiniTurtleJoyController(Node):
    def __init__(self):
        super().__init__('mini_turtle_joy_controller')
        
        # Publish pose for TF broadcaster
        self.pose_pub = self.create_publisher(Twist, '/robot_pose', 10)

        # Position tracking
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # Speed settings
        self.linear_speed = 0.01   # meters per step
        self.angular_speed = 0.05   # radians per step
        
        # Subscribe to joystick
        self.joy_sub = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10
        )
        
        self.get_logger().info('Mini Turtle Joy Controller started')

    def joy_callback(self, msg):
        linear = msg.axes[1]   # forward/backward
        angular = msg.axes[0]  # left/right rotation

        # Update yaw
        self.yaw += angular * self.angular_speed

        # Update x and y based on current yaw
        self.x += linear * self.linear_speed * math.cos(self.yaw)
        self.y += linear * self.linear_speed * math.sin(self.yaw)

        # Publish pose
        pose = Twist()
        pose.linear.x = self.x
        pose.linear.y = self.y
        pose.angular.z = self.yaw

        self.pose_pub.publish(pose)

        self.get_logger().info(f'x: {self.x:.2f}, y: {self.y:.2f}, yaw: {self.yaw:.2f}')

def main(args=None):
    rclpy.init(args=args)
    node = MiniTurtleJoyController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
