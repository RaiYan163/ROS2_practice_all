import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile, DurabilityPolicy
from turtlesim.msg import Pose
from std_msgs.msg import Bool
from turtle_action_interfaces.action import TurtleActionCustom
import time

class TurtleActionServer(Node):
    def __init__(self):
        super().__init__('turtle_action_server')

        self.callback_group = ReentrantCallbackGroup()

        # Action server
        self._action_server = ActionServer(
            self,
            TurtleActionCustom,
            'turtle_action',
            self.execute_callback,
            callback_group=self.callback_group
        )

        # Subscribe to turtle pose
        self.pose_subscriber = self.create_subscription(
            Pose,
            '/turtle1/pose',
            self.pose_callback,
            10,
            callback_group=self.callback_group
        )

        # Publisher for joystick enable/disable (transient local so late subscribers get the last message)
        latching_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.joystick_pub = self.create_publisher(Bool, '/joystick_enabled', latching_qos)

        # State variables
        self.current_pose = Pose()
        self.current_waypoint = 0

        # Waypoints (top-right, top-left, bottom-left, bottom-right)
        self.waypoints = [
            (9.0, 9.0),  # 1 - top right
            (2.0, 9.0),  # 2 - top left
            (2.0, 2.0),  # 3 - bottom left
            (9.0, 2.0),  # 4 - bottom right
        ]

        # Threshold for waypoint detection
        self.threshold = 1.5

        self.get_logger().info('Action Server is ready...')

    def pose_callback(self, msg):
        self.current_pose = msg

    def execute_callback(self, goal_handle):
        self.get_logger().info('Received goal: ' + goal_handle.request.command)

        if goal_handle.request.command != 'start':
            goal_handle.abort()
            return TurtleActionCustom.Result()

        # Enable joystick
        self.current_waypoint = 0
        msg = Bool()
        msg.data = True
        self.joystick_pub.publish(msg)
        self.get_logger().info('Joystick ENABLED')

        start_time = time.time()
        feedback_msg = TurtleActionCustom.Feedback()
        rate = self.create_rate(10)

        while self.current_waypoint < 4:
            # Send feedback
            feedback_msg.current_pose = self.current_pose
            goal_handle.publish_feedback(feedback_msg)

            # Check waypoint reached
            wx, wy = self.waypoints[self.current_waypoint]
            dist = ((self.current_pose.x - wx)**2 + (self.current_pose.y - wy)**2) ** 0.5
            if dist < self.threshold:
                self.get_logger().info(f'Waypoint {self.current_waypoint + 1} reached!')
                self.current_waypoint += 1

            rate.sleep()

        # Disable joystick
        msg.data = False
        self.joystick_pub.publish(msg)
        self.get_logger().info('Joystick DISABLED - Action complete!')

        # Send result
        total_time = time.time() - start_time
        goal_handle.succeed()
        result = TurtleActionCustom.Result()
        result.final_pose = self.current_pose
        result.total_time = total_time
        return result


def main(args=None):
    rclpy.init(args=args)
    node = TurtleActionServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    rclpy.shutdown()

if __name__ == '__main__':
    main()