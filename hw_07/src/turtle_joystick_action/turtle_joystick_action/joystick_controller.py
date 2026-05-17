import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

class JoystickController(Node):
    def __init__(self):
        super().__init__('joystick_controller')

        # Subscribe to joy topic
        self.joy_subscriber = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10
        )

        # Subscribe to joystick enabled topic (transient local to receive last published value)
        latching_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.enabled_subscriber = self.create_subscription(
            Bool,
            '/joystick_enabled',
            self.enabled_callback,
            latching_qos
        )

        # Publisher for cmd_vel
        self.cmd_vel_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)

        # Joystick enabled flag
        self.joystick_enabled = False

        self.get_logger().info('Joystick Controller is ready...')

    def enabled_callback(self, msg):
        self.joystick_enabled = msg.data
        if self.joystick_enabled:
            self.get_logger().info('Joystick ENABLED')
        else:
            self.get_logger().info('Joystick DISABLED')

    def joy_callback(self, msg):
        if not self.joystick_enabled:
            return

        twist = Twist()
        twist.linear.x = msg.axes[1] * 2.0   # forward/backward
        twist.angular.z = msg.axes[0] * 2.0  # left/right

        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = JoystickController()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()