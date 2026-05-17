#!/usr/bin/env python3
#
# Joystick Teleop for OpenMANIPULATOR-X
# Package: open_manipulator_raiyan
#
# Controls robot arm joints using a PlayStation controller
# Publishes JointTrajectory to /arm_controller/joint_trajectory

from control_msgs.action import GripperCommand
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from sensor_msgs.msg import Joy
from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint


class JoyTeleop(Node):

    def __init__(self):
        super().__init__('joy_teleop')

        self.arm_joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
        self.arm_joint_positions = [0.0, 0.0, 0.0, 0.0]
        self.joint_received = False

        self.joint_limits = [
            (-3.14, 3.14),
            (-1.57, 1.57),
            (-1.40, 1.57),
            (-1.80, 2.00),
        ]

        self.gripper_max = 0.019
        self.gripper_min = -0.01
        self.gripper_position = 0.0

        self.declare_parameter('joint_step', 0.08)
        self.declare_parameter('axis_deadzone', 0.12)
        self.declare_parameter('gripper_hold_rate', 0.55)

        self.joint_step = float(self.get_parameter('joint_step').value)
        self.deadzone = float(self.get_parameter('axis_deadzone').value)
        self.gripper_hold_rate = float(self.get_parameter('gripper_hold_rate').value)

        self._prev_joy_time = None

        self.BTN_GRIPPER_OPEN = 4
        self.BTN_GRIPPER_CLOSE = 5
        self.BTN_PRINT_STATES = 8

        self.arm_publisher = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10
        )
        self.gripper_client = ActionClient(
            self, GripperCommand, '/gripper_controller/gripper_cmd'
        )
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, 10
        )
        self.joy_sub = self.create_subscription(
            Joy, '/joy', self.joy_callback, 10
        )
        self.last_buttons = []

        self.get_logger().info('=== Joystick Teleop for OpenMANIPULATOR-X ===')
        self.get_logger().info(
            f'joint_step={self.joint_step}, axis_deadzone={self.deadzone}, '
            f'gripper_hold_rate={self.gripper_hold_rate}'
        )
        self.get_logger().info('Waiting for /joint_states...')
        self.get_logger().info('Make sure joy_node is running: ros2 run joy joy_node')

    def joint_state_callback(self, msg: JointState):
        if not self.joint_received:
            self.get_logger().info('Received initial joint states!')
            self.print_controls()

        for i, joint_name in enumerate(self.arm_joint_names):
            if joint_name in msg.name:
                idx = msg.name.index(joint_name)
                self.arm_joint_positions[i] = msg.position[idx]

        if 'gripper_left_joint' in msg.name:
            idx = msg.name.index('gripper_left_joint')
            self.gripper_position = msg.position[idx]

        self.joint_received = True

    def print_controls(self):
        self.get_logger().info('--- Hold-to-select + 2nd axis ---')
        self.get_logger().info('Hold btn 1-4 (indices 0-3): select joint 1-4')
        self.get_logger().info('axes[1]: move selected joint')
        self.get_logger().info('Multiple select held: lowest joint wins')
        self.get_logger().info(
            f'L1 (idx {self.BTN_GRIPPER_OPEN}): hold open '
            f'({self.gripper_hold_rate:.2f} span/s)'
        )
        self.get_logger().info(
            f'R1 (idx {self.BTN_GRIPPER_CLOSE}): hold close '
            f'({self.gripper_hold_rate:.2f} span/s)'
        )
        self.get_logger().info(f'Print joint states: button {self.BTN_PRINT_STATES}')
        self.get_logger().info('-------------------------------')

    def selected_arm_joint_index(self, buttons):
        for i in range(min(4, len(buttons))):
            if buttons[i] == 1:
                return i
        return None

    def rising_edge(self, buttons, index):
        if index >= len(buttons):
            return False
        if index >= len(self.last_buttons):
            return buttons[index] == 1
        return buttons[index] == 1 and self.last_buttons[index] == 0

    def axis_command(self, value):
        dz = self.deadzone
        if abs(value) <= dz:
            return 0.0
        sign = 1.0 if value > 0.0 else -1.0
        mag = (abs(value) - dz) / max(1e-6, (1.0 - dz))
        return sign * min(1.0, mag)

    def clamp_joint(self, joint_idx, value):
        min_val, max_val = self.joint_limits[joint_idx]
        return max(min_val, min(max_val, value))

    def joy_callback(self, msg: Joy):
        if not self.joint_received:
            return

        axes = list(msg.axes)
        buttons = list(msg.buttons)

        arm_changed = False
        selected = self.selected_arm_joint_index(buttons)
        if selected is not None and len(axes) > 1:
            axis_val = self.axis_command(axes[1])
            if axis_val != 0.0:
                new_pos = (
                    self.arm_joint_positions[selected]
                    + axis_val * self.joint_step
                )
                self.arm_joint_positions[selected] = self.clamp_joint(
                    selected, new_pos
                )
                arm_changed = True

        if arm_changed:
            self.send_arm_command()

        now = self.get_clock().now()
        if self._prev_joy_time is None:
            dt = 0.02
        else:
            dt = (now - self._prev_joy_time).nanoseconds * 1e-9
            dt = max(0.001, min(dt, 0.1))
        self._prev_joy_time = now

        span = self.gripper_max - self.gripper_min
        step = self.gripper_hold_rate * span * dt

        open_held = (
            len(buttons) > self.BTN_GRIPPER_OPEN
            and buttons[self.BTN_GRIPPER_OPEN] == 1
        )
        close_held = (
            len(buttons) > self.BTN_GRIPPER_CLOSE
            and buttons[self.BTN_GRIPPER_CLOSE] == 1
        )

        if open_held:
            target = min(self.gripper_position + step, self.gripper_max)
            if target > self.gripper_position + 1e-7:
                self.send_gripper_command(target)
        elif close_held:
            target = max(self.gripper_position - step, self.gripper_min)
            if target < self.gripper_position - 1e-7:
                self.send_gripper_command(target)

        if self.rising_edge(buttons, self.BTN_PRINT_STATES):
            self.print_joint_states()

        self.last_buttons = buttons

    def send_arm_command(self):
        msg = JointTrajectory()
        msg.joint_names = self.arm_joint_names
        point = JointTrajectoryPoint()
        point.positions = list(self.arm_joint_positions)
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = 100_000_000
        msg.points.append(point)
        self.arm_publisher.publish(msg)

    def send_gripper_command(self, position: float):
        if not self.gripper_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('Gripper action server not available')
            return
        goal = GripperCommand.Goal()
        goal.command.position = position
        goal.command.max_effort = 10.0
        future = self.gripper_client.send_goal_async(goal)
        future.add_done_callback(self.gripper_goal_callback)

    def gripper_goal_callback(self, future):
        try:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().warn('Gripper goal rejected')
        except Exception as e:
            self.get_logger().error(f'Gripper error: {e}')

    def print_joint_states(self):
        self.get_logger().info('=== Current Joint States ===')
        for i, name in enumerate(self.arm_joint_names):
            self.get_logger().info(f'  {name}: {self.arm_joint_positions[i]:.4f} rad')
        self.get_logger().info(f'  gripper: {self.gripper_position:.4f}')
        self.get_logger().info('============================')


def main(args=None):
    rclpy.init(args=args)
    node = JoyTeleop()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down joystick teleop...')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
