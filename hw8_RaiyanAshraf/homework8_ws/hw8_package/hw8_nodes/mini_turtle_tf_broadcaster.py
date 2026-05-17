import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist
from tf2_ros import TransformBroadcaster
import math

class MiniTurtleTFBroadcaster(Node):
    def __init__(self):
        super().__init__('mini_turtle_tf_broadcaster')
        
        # Create the TF2 broadcaster
        self.broadcaster = TransformBroadcaster(self)
        
        # Robot position in the world (starts at origin)
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0
        self.yaw = 0.0  # rotation around Z axis

        # Subscribe to pose from joy controller
        self.pose_sub = self.create_subscription(
            Twist,
            '/robot_pose',
            self.pose_callback,
            10
        )
        
        # Publish at 50Hz
        self.timer = self.create_timer(0.02, self.broadcast_transform)
        
        self.get_logger().info('Mini Turtle TF Broadcaster started')

    def pose_callback(self, msg):
        self.x = msg.linear.x
        self.y = msg.linear.y
        self.yaw = msg.angular.z

    def broadcast_transform(self):
        t = TransformStamped()
        
        # Timestamp and frame names
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'world'            # parent frame
        t.child_frame_id = 'base_footprint'    # child frame
        
        # Position
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = self.z
        
        # Orientation as quaternion (yaw only — rotation around Z)
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = math.sin(self.yaw / 2.0)
        t.transform.rotation.w = math.cos(self.yaw / 2.0)
        
        # Publish the transform
        self.broadcaster.sendTransform(t)

def main(args=None):
    rclpy.init(args=args)
    node = MiniTurtleTFBroadcaster()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()