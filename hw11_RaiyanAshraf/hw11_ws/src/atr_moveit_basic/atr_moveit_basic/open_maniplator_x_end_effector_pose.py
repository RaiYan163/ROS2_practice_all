#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from tf2_ros import Buffer, TransformListener

import math


def euler_from_quaternion(x, y, z, w):
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(t0, t1)

    t2 = +2.0 * (w * y - z * x)
    t2 = max(min(t2, 1.0), -1.0)
    pitch = math.asin(t2)

    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(t3, t4)

    return roll, pitch, yaw


class EEReader(Node):
    def __init__(self):
        super().__init__("ee_pose_reader")

        # 🔧 Change if needed
        self.base_frame = "world"
        self.ee_link = "end_effector_link"

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.timer = self.create_timer(1.0, self.print_pose)  # 1 Hz

        self.get_logger().info("EE pose reader started")

    def print_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.ee_link,
                rclpy.time.Time(),
                timeout=Duration(seconds=1.0)
            )

            # position
            px = transform.transform.translation.x
            py = transform.transform.translation.y
            pz = transform.transform.translation.z

            # orientation
            qx = transform.transform.rotation.x
            qy = transform.transform.rotation.y
            qz = transform.transform.rotation.z
            qw = transform.transform.rotation.w

            roll, pitch, yaw = euler_from_quaternion(qx, qy, qz, qw)

            self.get_logger().info(
                f"px:{px:.3f}, py:{py:.3f}, pz:{pz:.3f}, "
                f"ax:{roll:.3f}, ay:{pitch:.3f}, az:{yaw:.3f}"
            )

        except Exception as e:
            self.get_logger().warn(f"TF not ready: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = EEReader()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
