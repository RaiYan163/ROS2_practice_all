#!/usr/bin/env python3

import sys
import threading
import termios
import tty
import select
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_srvs.srv import Trigger
from control_msgs.msg import JointJog
from control_msgs.action import GripperCommand


# =========================
# Constants
# =========================
ARM_JOINT_TOPIC = "/servo_node/delta_joint_cmds"
ROS_QUEUE_SIZE = 10
ARM_JOINT_VEL = 0.5
BASE_FRAME_ID = "world"

KEYCODE_1 = "1"
KEYCODE_2 = "2"
KEYCODE_3 = "3"
KEYCODE_4 = "4"
KEYCODE_Q = "q"
KEYCODE_W = "w"
KEYCODE_E = "e"
KEYCODE_R = "r"
KEYCODE_O = "o"
KEYCODE_P = "p"
KEYCODE_ESC = "\x1b"
KEYCODE_CTRL_C = "\x03"


# =========================
# Keyboard Reader
# =========================
class KeyboardReader:
    def __init__(self):
        self.fd = sys.stdin.fileno()
        self.old_settings = termios.tcgetattr(self.fd)
        tty.setraw(self.fd)

    def read_one(self):
        rlist, _, _ = select.select([sys.stdin], [], [], None)
        if rlist:
            return sys.stdin.read(1)
        raise RuntimeError("read failed")

    def shutdown(self):
        termios.tcsetattr(self.fd, termios.TCSANOW, self.old_settings)


# =========================
# Keyboard Servo Node
# =========================
class KeyboardServo(Node):
    def __init__(self):
        super().__init__("servo_keyboard_input")

        self.publish_joint = False
        self.publish_gripper = False
        self.running = True

        self.input_reader = KeyboardReader()

        self.servo_start_client = self.create_client(
            Trigger, "/servo_node/start_servo"
        )
        self.servo_stop_client = self.create_client(
            Trigger, "/servo_node/stop_servo"
        )

        self.joint_pub = self.create_publisher(
            JointJog, ARM_JOINT_TOPIC, ROS_QUEUE_SIZE
        )

        self.gripper_action_client = ActionClient(
            self,
            GripperCommand,
            "gripper_controller/gripper_cmd"
        )

        self.joint_msg = JointJog()

        self.pub_thread = threading.Thread(target=self.pub_loop, daemon=True)
        self.pub_thread.start()

    def destroy_node(self):
        try:
            self.stop_moveit_servo()
        except Exception as e:
            self.get_logger().warn(f"\rFailed to stop moveit_servo cleanly: {e}")

        try:
            self.input_reader.shutdown()
        except Exception:
            pass

        super().destroy_node()

    def connect_moveit_servo(self):
        for i in range(10):
            if self.servo_start_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info("\rSUCCESS TO CONNECT SERVO START SERVER")
                break
            self.get_logger().warn("\rWAIT TO CONNECT SERVO START SERVER")
            if i == 9:
                self.get_logger().error(
                    "\rfail to connect moveit_servo. "
                    "\rplease launch 'servo.launch' at "
                    "\r'open_manipulator_x_moveit_configs' pkg."
                )

        for i in range(10):
            if self.servo_stop_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info("\rSUCCESS TO CONNECT SERVO STOP SERVER")
                break
            self.get_logger().warn("\rWAIT TO CONNECT SERVO STOP SERVER")
            if i == 9:
                self.get_logger().error(
                    "\rfail to connect moveit_servo."
                    "\rplease launch 'servo.launch' at "
                    "\r'open_manipulator_x_moveit_configs' pkg."
                )

    def start_moveit_servo(self):
        self.get_logger().info("\rcall 'moveit_servo' start srv.")
        req = Trigger.Request()
        future = self.servo_start_client.call_async(req)

        timeout_sec = 1.0
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.05)

        if future.done():
            self.get_logger().info("\rSUCCESS to start 'moveit_servo'")
            try:
                _ = future.result()
            except Exception as e:
                self.get_logger().error(f"\rService call failed: {e}")
        else:
            self.get_logger().error(
                "\rFAIL to start 'moveit_servo', execute without 'moveit_servo'"
            )

    def stop_moveit_servo(self):
        self.get_logger().info("\rcall 'moveit_servo' END srv.")
        if not self.servo_stop_client.service_is_ready():
            return

        req = Trigger.Request()
        future = self.servo_stop_client.call_async(req)

        timeout_sec = 1.0
        start_time = time.time()
        while not future.done() and (time.time() - start_time) < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.05)

        if future.done():
            self.get_logger().info("\rSUCCESS to stop 'moveit_servo'")

    def send_goal(self, position: float):
        if not self.gripper_action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("\rGripper action server not available")
            return

        goal_msg = GripperCommand.Goal()
        goal_msg.command.position = position
        goal_msg.command.max_effort = 100.0

        self.get_logger().info("\rSending goal")
        send_goal_future = self.gripper_action_client.send_goal_async(
            goal_msg,
            feedback_callback=None
        )
        send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        try:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().warn("\rGripper goal rejected")
                return

            self.get_logger().info("\rGripper goal accepted")
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.goal_result_callback)
        except Exception as e:
            self.get_logger().error(f"\rFailed to send goal: {e}")

    def goal_result_callback(self, future):
        try:
            result = future.result().result
            self.get_logger().info(f"\rGripper action completed: {result}")
        except Exception as e:
            self.get_logger().error(f"\rFailed to get gripper result: {e}")

    def pub_loop(self):
        while rclpy.ok() and self.running:
            if self.publish_joint:
                self.joint_msg.header.stamp = self.get_clock().now().to_msg()
                self.joint_msg.header.frame_id = BASE_FRAME_ID
                self.joint_pub.publish(self.joint_msg)
                self.publish_joint = False
                self.get_logger().info("\rJoint PUB")

            if self.publish_gripper:
                self.publish_gripper = False

            time.sleep(0.01)

    def key_loop(self):
        self.connect_moveit_servo()
        self.start_moveit_servo()

        print("\rReading from keyboard")
        print("\r---------------------------")
        print("\rJoint Control Keys:")
        print("\r  1/q: Joint1 +/-")
        print("\r  2/w: Joint2 +/-")
        print("\r  3/e: Joint3 +/-")
        print("\r  4/r: Joint4 +/-")
        print("\rUse o|p to open/close the gripper.")
        print("\r'ESC' to quit.")

        servoing = True

        while servoing and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.01)

            try:
                c = self.input_reader.read_one()
            except RuntimeError:
                self.get_logger().error("\rread() failed")
                return -1

            self.get_logger().info(f"\rvalue: 0x{ord(c):02X}")

            #self.joint_msg.joint_names.clear()
            #self.joint_msg.velocities.clear()
            self.joint_msg.joint_names = []
            self.joint_msg.velocities = []

            if c == KEYCODE_1:
                self.joint_msg.joint_names.append("joint1")
                self.joint_msg.velocities.append(ARM_JOINT_VEL)
                self.publish_joint = True
                self.get_logger().info("\rJoint1 +")

            elif c == KEYCODE_2:
                self.joint_msg.joint_names.append("joint2")
                self.joint_msg.velocities.append(ARM_JOINT_VEL)
                self.publish_joint = True
                self.get_logger().info("\rJoint2 +")

            elif c == KEYCODE_3:
                self.joint_msg.joint_names.append("joint3")
                self.joint_msg.velocities.append(ARM_JOINT_VEL)
                self.publish_joint = True
                self.get_logger().info("\rJoint3 +")

            elif c == KEYCODE_4:
                self.joint_msg.joint_names.append("joint4")
                self.joint_msg.velocities.append(ARM_JOINT_VEL)
                self.publish_joint = True
                self.get_logger().info("\rJoint4 +")

            elif c == KEYCODE_Q:
                self.joint_msg.joint_names.append("joint1")
                self.joint_msg.velocities.append(-ARM_JOINT_VEL)
                self.publish_joint = True
                self.get_logger().info("\rJoint1 -")

            elif c == KEYCODE_W:
                self.joint_msg.joint_names.append("joint2")
                self.joint_msg.velocities.append(-ARM_JOINT_VEL)
                self.publish_joint = True
                self.get_logger().info("\rJoint2 -")

            elif c == KEYCODE_E:
                self.joint_msg.joint_names.append("joint3")
                self.joint_msg.velocities.append(-ARM_JOINT_VEL)
                self.publish_joint = True
                self.get_logger().info("\rJoint3 -")

            elif c == KEYCODE_R:
                self.joint_msg.joint_names.append("joint4")
                self.joint_msg.velocities.append(-ARM_JOINT_VEL)
                self.publish_joint = True
                self.get_logger().info("\rJoint4 -")

            elif c == KEYCODE_O:
                self.send_goal(0.019)
                self.publish_gripper = True
                self.get_logger().info("\rGripper Open")

            elif c == KEYCODE_P:
                self.send_goal(-0.01)
                self.publish_gripper = True
                self.get_logger().info("\rGripper Close")

            elif c == KEYCODE_ESC or c == KEYCODE_CTRL_C:
                self.get_logger().info("\rquit")
                servoing = False

            else:
                self.get_logger().warn(f"\rUnassigned input : {c}")

        self.running = False
        return 0


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardServo()

    try:
        rc = node.key_loop()
    except KeyboardInterrupt:
        rc = 0
    finally:
        node.destroy_node()
        rclpy.shutdown()

    return rc


if __name__ == "__main__":
    main()
