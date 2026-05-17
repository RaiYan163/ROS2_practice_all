import rclpy
from rclpy.node import Node
from turtlesim.srv import Spawn
from turtlesim.msg import Pose
from geometry_msgs.msg import Twist
import random


class MadTurtleControl(Node):
    def __init__(self):
        super().__init__('mad_turtle_control')

        # Spawn
        self.spawn_client = self.create_client(Spawn, '/spawn')
        while not self.spawn_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /spawn service...')
        self.send_spawn_request()

        # Publisher
        self.cmd_vel_pub = self.create_publisher(Twist, '/mad_turtle/cmd_vel', 10)

        # Subscriber
        self.pose_sub = self.create_subscription(Pose, '/mad_turtle/pose', self.pose_callback, 10)

        # State
        self.current_pose = None
        self.state = 'MOVING'
        self.margin = 1.0
        self.linear_speed = 1.0

        # Rotation variables
        self.rotate_speed = 0.0
        self.rotate_duration = 0.0
        self.rotate_start_time = None
        self.cooldown_end_time = None

        # Timer at 10Hz
        self.timer = self.create_timer(0.1, self.timer_callback)

        self.get_logger().info('MadTurtleControl started!')

    def send_spawn_request(self):
        request = Spawn.Request()
        request.x = 8.0
        request.y = 8.0
        request.theta = 0.0
        request.name = 'mad_turtle'
        future = self.spawn_client.call_async(request)
        future.add_done_callback(self.spawn_done_callback)

    def spawn_done_callback(self, future):
        try:
            result = future.result()
            self.get_logger().info(f'Spawned: {result.name}')
        except Exception as e:
            self.get_logger().error(f'Spawn failed: {e}')

    def pose_callback(self, msg):
        self.current_pose = msg

    def is_near_boundary(self):
        x = self.current_pose.x
        y = self.current_pose.y
        return (x < self.margin or x > 11.0 - self.margin or
                y < self.margin or y > 11.0 - self.margin)

    def start_rotation(self):
        self.rotate_speed = random.uniform(0.5, 2.5) * random.choice([1, -1])
        self.rotate_duration = random.uniform(0.3, 1.2)
        self.rotate_start_time = self.get_clock().now()
        self.state = 'ROTATING'
        self.get_logger().info(f'Boundary hit! Rotating: speed={self.rotate_speed:.2f}, duration={self.rotate_duration:.2f}s')

    def timer_callback(self):
        if self.current_pose is None:
            return

        twist = Twist()

        if self.state == 'MOVING':
            if self.cooldown_end_time is not None:
                elapsed = (self.get_clock().now() - self.cooldown_end_time).nanoseconds / 1e9
                if elapsed < 1.0:
                    twist.linear.x = self.linear_speed
                    self.cmd_vel_pub.publish(twist)
                    return

            if self.is_near_boundary():
                self.start_rotation()
            else:
                twist.linear.x = self.linear_speed

        elif self.state == 'ROTATING':
            elapsed = (self.get_clock().now() - self.rotate_start_time).nanoseconds / 1e9
            if elapsed >= self.rotate_duration:
                self.state = 'MOVING'
                self.cooldown_end_time = self.get_clock().now()
                self.get_logger().info('Rotation done, resuming movement')
            else:
                twist.angular.z = self.rotate_speed

        self.cmd_vel_pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = MadTurtleControl()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()