#!/usr/bin/env python3

import time
import threading

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from std_srvs.srv import Trigger
from control_msgs.msg import JointJog
from control_msgs.action import GripperCommand
from sensor_msgs.msg import Joy
from sensor_msgs.msg import JointState

ARM_JOINT_TOPIC = "/servo_node/delta_joint_cmds"
ROS_QUEUE_SIZE = 10
ARM_JOINT_VEL = 0.5
BASE_FRAME_ID = "world"

my_gripper_position_goal = 0
my_goal_pose = None

class JoyServo(Node):
    def __init__(self):
        super().__init__("servo_joy_input")

        self.publish_joint = False
        self.publish_gripper = False
        self.running = True

        self.last_buttons = []
        self.last_axes = []

        self.joint_msg = JointJog()

        self.servo_start_client = self.create_client(
            Trigger, "/servo_node/start_servo"
        )
        self.servo_stop_client = self.create_client(
            Trigger, "/servo_node/stop_servo"
        )

        self.joint_pub = self.create_publisher(
            JointJog, ARM_JOINT_TOPIC, ROS_QUEUE_SIZE
        )

        self.joy_sub = self.create_subscription(
            Joy,
            "/joy",
            self.joy_callback,
            10
        )

        self.gripper_action_client = ActionClient(
            self,
            GripperCommand,
            "gripper_controller/gripper_cmd"
        )


        self.joint_state_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            10
        )
        self.current_joint_states = None

        self.pub_thread = threading.Thread(target=self.pub_loop, daemon=True)
        self.pub_thread.start()

        self.connect_moveit_servo()
        self.start_moveit_servo()

        self.get_logger().info("Joystick teleop ready.")
        self.get_logger().info("Make sure joy_node is publishing /joy.")


    def joint_state_callback(self, msg: JointState):
        self.current_joint_states = msg

    def print_current_state(self):
        if self.current_joint_states is None:
            self.get_logger().warn("No joint_states received yet")
            return

        names = self.current_joint_states.name
        positions = self.current_joint_states.position

        state_dict = dict(zip(names, positions))

        # joint names
        joint_names = ["joint1", "joint2", "joint3", "joint4"]

        self.get_logger().info("===== Current Robot State =====")

        for j in joint_names:
            if j in state_dict:
                self.get_logger().info(f"{j}: {state_dict[j]:.4f}")
            else:
                self.get_logger().warn(f"{j}: not found")

        # gripper name ("gripper_left_joint and gripper_right_joint_mimic")
        if "gripper_left_joint" in state_dict:
            self.get_logger().info(f"gripper: {state_dict['gripper_left_joint']:.4f}")
        elif "gripper_right_joint_mimic" in state_dict:
            self.get_logger().info(f"gripper: {state_dict['gripper_right_joint_mimic']:.4f}")
        else:
            self.get_logger().warn("gripper joint not found")

        self.get_logger().info("===============================")

    def get_curent_gripper_state(self):
        if self.current_joint_states is None:
            self.get_logger().warn("No joint_states received yet")
            return
        names = self.current_joint_states.name
        positions = self.current_joint_states.position
        state_dict = dict(zip(names, positions))
        # gripper name ("gripper_left_joint and gripper_right_joint_mimic")
        if "gripper_left_joint" in state_dict:
            self.get_logger().info(f"gripper: {state_dict['gripper_left_joint']:.4f}")
        elif "gripper_right_joint_mimic" in state_dict:
            self.get_logger().info(f"gripper: {state_dict['gripper_right_joint_mimic']:.4f}")
        else:
            self.get_logger().warn("gripper joint not found")

        self.get_logger().info("===============================")


    def save_current_pose(self):
        if self.current_joint_states is None:
            self.get_logger().warn("No joint_states received yet")
            return
        global  my_goal_pose
        my_goal_pose = self.current_joint_states

        names = my_goal_pose.name
        positions = my_goal_pose.position

        state_dict = dict(zip(names, positions))

        # joint names
        joint_names = ["joint1", "joint2", "joint3", "joint4"]

        self.get_logger().info("===== Saving Current Robot State =====")

        for j in joint_names:
            if j in state_dict:
                self.get_logger().info(f"{j}: {state_dict[j]:.4f}")
            else:
                self.get_logger().warn(f"{j}: not found")
        # gripper name ("gripper_left_joint and gripper_right_joint_mimic")
        if "gripper_left_joint" in state_dict:
            self.get_logger().info(f"gripper: {state_dict['gripper_left_joint']:.4f}")
        elif "gripper_right_joint_mimic" in state_dict:
            self.get_logger().info(f"gripper: {state_dict['gripper_right_joint_mimic']:.4f}")
        else:
            self.get_logger().warn("gripper joint not found")

        self.get_logger().info("===============================")

    def moveit_goal_gripper_pose(self):
        if not self.gripper_action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("Gripper action server not available")
            return

        global  my_goal_pose
        if my_goal_pose is None:
            self.get_logger().warn("No Goal joint_states received yet")
            return

        names = my_goal_pose.name
        positions = my_goal_pose.position

        state_dict = dict(zip(names, positions))
        if "gripper_left_joint" in state_dict:
            position = round(state_dict['gripper_right_joint_mimic'], 4)

        goal_msg = GripperCommand.Goal()
        global my_gripper_position_goal 
        my_gripper_position_goal = position        
        goal_msg.command.position = position
        goal_msg.command.max_effort = 100.0

        self.get_logger().info(f"Sending gripper goal: {position}")
        future = self.gripper_action_client.send_goal_async(goal_msg)
        future.add_done_callback(self.goal_response_callback)             




    def destroy_node(self):
        try:
            self.stop_moveit_servo()
        except Exception as e:
            self.get_logger().warn(f"Failed to stop moveit_servo cleanly: {e}")
        self.running = False
        super().destroy_node()

    def connect_moveit_servo(self):
        for i in range(10):
            if self.servo_start_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info("Connected to servo start server")
                break
            self.get_logger().warn("Waiting for servo start server...")
            if i == 9:
                self.get_logger().error(
                    "Failed to connect servo start server. "
                    "Please launch MoveIt Servo."
                )

        for i in range(10):
            if self.servo_stop_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info("Connected to servo stop server")
                break
            self.get_logger().warn("Waiting for servo stop server...")
            if i == 9:
                self.get_logger().error(
                    "Failed to connect servo stop server. "
                    "Please launch MoveIt Servo."
                )

    def start_moveit_servo(self):
        self.get_logger().info("Calling moveit_servo start service")
        req = Trigger.Request()
        future = self.servo_start_client.call_async(req)

        start_time = time.time()
        while not future.done() and (time.time() - start_time) < 1.0:
            rclpy.spin_once(self, timeout_sec=0.05)

        if future.done():
            self.get_logger().info("MoveIt Servo started")
        else:
            self.get_logger().error("Failed to start MoveIt Servo")

    def stop_moveit_servo(self):
        self.get_logger().info("Calling moveit_servo stop service")

        if not self.servo_stop_client.service_is_ready():
            return

        req = Trigger.Request()
        future = self.servo_stop_client.call_async(req)

        start_time = time.time()
        while not future.done() and (time.time() - start_time) < 1.0:
            rclpy.spin_once(self, timeout_sec=0.05)

        if future.done():
            self.get_logger().info("MoveIt Servo stopped")

    def send_goal(self, position: float):
        if not self.gripper_action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("Gripper action server not available")
            return

        goal_msg = GripperCommand.Goal()
        global my_gripper_position_goal 
        my_gripper_position_goal = position        
        goal_msg.command.position = position
        goal_msg.command.max_effort = 100.0

        self.get_logger().info(f"Sending gripper goal: {position}")
        future = self.gripper_action_client.send_goal_async(goal_msg)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        try:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().warn("Gripper goal rejected")
                return

            self.get_logger().info("Gripper goal accepted")
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.goal_result_callback)
        except Exception as e:
            self.get_logger().error(f"Failed to send gripper goal: {e}")

    def goal_result_callback(self, future):
        try:
            _ = future.result().result
            self.get_logger().info("Gripper action completed")
        except Exception as e:
            self.get_logger().error(f"Failed to get gripper result: {e}")

    def rising_edge(self, buttons, index):
        if index >= len(buttons):
            return False
        if index >= len(self.last_buttons):
            return buttons[index] == 1
        return buttons[index] == 1 and self.last_buttons[index] == 0

    def joy_callback(self, msg: Joy):
        axes = list(msg.axes)
        buttons = list(msg.buttons)

        # reset joint command every callback
        self.joint_msg.joint_names = []
        self.joint_msg.velocities = []

        #
        # Example mapping
        #
        # axes[0] left stick left/right   -> joint1
        # axes[1] left stick up/down      -> joint2
        # axes[2] right stick left/right  -> joint3
        # axes[3] right stick up/down     -> joint4
        #
        # buttons[0] A -> gripper open
        # buttons[1] B -> gripper close
        #
        # buttons[7] A -> gripper opening
        # buttons[5] B -> gripper closing
        #
        # buttons[4] Start -> start servo
        # buttons[6] Back  -> stop servo
        #

        deadzone = 0.2
        commanded = False
        

        # joint1
        if len(axes) > 0 and abs(axes[0]) > deadzone:
            self.joint_msg.joint_names = ["joint1"]
            self.joint_msg.velocities = [ARM_JOINT_VEL * (axes[0]*10)]
            commanded = True

        # joint2
        elif len(axes) > 1 and abs(axes[1]) > deadzone:
            self.joint_msg.joint_names = ["joint2"]
            self.joint_msg.velocities = [ARM_JOINT_VEL * (axes[1]*10)]
            commanded = True

        # joint3
        elif len(axes) > 3 and abs(axes[2]) > deadzone:
            self.joint_msg.joint_names = ["joint3"]
            self.joint_msg.velocities = [ARM_JOINT_VEL * (axes[2]*10)]
            commanded = True

        # joint4
        elif len(axes) > 4 and abs(axes[3]) > deadzone:
            self.joint_msg.joint_names = ["joint4"]
            self.joint_msg.velocities = [ARM_JOINT_VEL * (axes[3]*10)]
            commanded = True




        if commanded:
            self.publish_joint = True
            self.get_logger().info(
                f"Joint command: {self.joint_msg.joint_names[0]} "
                f"{self.joint_msg.velocities[0]:.3f}"
            )

        # button edge detection for gripper / services
        if self.rising_edge(buttons, 0):   # A
            self.send_goal(0.019)
            self.get_logger().info("Gripper Open")

        if self.rising_edge(buttons, 1):   # B
            self.send_goal(-0.01)
            self.get_logger().info("Gripper Close")

        if self.rising_edge(buttons, 2):   #  pring current gripper state
            self.get_curent_gripper_state()

        if self.rising_edge(buttons, 3):   #  listing current joint state
            self.print_current_state()

        if self.rising_edge(buttons, 8):   #  save current pose (joint states) 
            self.save_current_pose()

        if self.rising_edge(buttons, 9):   #  moveit saved pose (joint states) -- simple -- need to use Action as goal 
            self.moveit_goal_gripper_pose()


        if self.rising_edge(buttons, 7):   # Grapper close            
            val = my_gripper_position_goal + 0.001
            if val > 0.019:
            	val = 0.019
            self.send_goal(val)
            self.get_logger().info("Gripper Opening")
            

        if self.rising_edge(buttons, 5):   # Grapper open
            val = my_gripper_position_goal - 0.001
            if val < -0.01:
            	val = -0.01
            self.send_goal(val)
            self.get_logger().info("Gripper Closing")


        if self.rising_edge(buttons, 4):   # Start
            self.start_moveit_servo()

        if self.rising_edge(buttons, 6):   # Back
            self.stop_moveit_servo()

        self.last_buttons = buttons
        self.last_axes = axes

    def pub_loop(self):
        while rclpy.ok() and self.running:
            if self.publish_joint:
                self.joint_msg.header.stamp = self.get_clock().now().to_msg()
                self.joint_msg.header.frame_id = BASE_FRAME_ID
                self.joint_pub.publish(self.joint_msg)
                self.publish_joint = False
            time.sleep(0.01)


def main(args=None):
    rclpy.init(args=args)
    node = JoyServo()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
