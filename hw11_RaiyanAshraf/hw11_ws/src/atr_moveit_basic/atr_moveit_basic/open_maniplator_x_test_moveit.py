#!/usr/bin/env python3

import math
import sys
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import RobotState, Constraints, JointConstraint
from control_msgs.action import FollowJointTrajectory


def quaternion_from_euler(roll: float, pitch: float, yaw: float):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return qx, qy, qz, qw


class OpenManipulatorXIKClient(Node):
    def __init__(self):
        super().__init__("open_manipulator_x_ik_client")

        # check with open_manipulator_x.srdf
        self.group_name = "arm"
        self.ik_link_name ="end_effector_link"  #"gripper"  #"gripper_link"
        self.base_frame = "world"

        # Trajectory controller action topic
        self.trajectory_action_name = "/arm_controller/follow_joint_trajectory"

        # Expected arm joints
        self.arm_joints = ["joint1", "joint2", "joint3", "joint4"]

        self.current_joint_state: Optional[JointState] = None

        self.joint_state_sub = self.create_subscription(
            JointState,
            "/joint_states",
            self.joint_state_callback,
            10,
        )

        self.ik_client = self.create_client(GetPositionIK, "/compute_ik")

        self.traj_client = ActionClient(
            self,
            FollowJointTrajectory,
            self.trajectory_action_name,
        )

        self.get_logger().info("Waiting for /compute_ik service...")
        self.ik_client.wait_for_service()

        self.get_logger().info(
            f"Waiting for trajectory action server: {self.trajectory_action_name}"
        )
        self.traj_client.wait_for_server()

        self.get_logger().info("IK client ready")

    def joint_state_callback(self, msg: JointState):
        self.current_joint_state = msg

    def get_current_joint_map(self) -> Dict[str, float]:
        if self.current_joint_state is None:
            return {}

        return {
            name: pos
            for name, pos in zip(self.current_joint_state.name, self.current_joint_state.position)
        }

    def wait_for_joint_states(self, timeout_sec: float = 3.0) -> bool:
        start = self.get_clock().now().nanoseconds / 1e9
        while rclpy.ok():
            if self.current_joint_state is not None:
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
            now = self.get_clock().now().nanoseconds / 1e9
            if now - start > timeout_sec:
                return False
        return False

    def build_pose_stamped(self, x: float, y: float, z: float,
                           roll: float, pitch: float, yaw: float) -> PoseStamped:
        qx, qy, qz, qw = quaternion_from_euler(roll, pitch, yaw)

        pose = PoseStamped()
        pose.header.frame_id = self.base_frame
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)

        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        return pose


    def build_seed_robot_state(self) -> RobotState:
        robot_state = RobotState()

        if self.current_joint_state is None:
            return robot_state

        keep = {"joint1", "joint2", "joint3", "joint4"}

        filtered = JointState()
        filtered.header = self.current_joint_state.header
        filtered.name = []
        filtered.position = []
        filtered.velocity = []
        filtered.effort = []

        for i, name in enumerate(self.current_joint_state.name):
            if name not in keep:
                continue

            filtered.name.append(name)

            if i < len(self.current_joint_state.position):
                filtered.position.append(self.current_joint_state.position[i])
            if i < len(self.current_joint_state.velocity):
                filtered.velocity.append(self.current_joint_state.velocity[i])
            if i < len(self.current_joint_state.effort):
                filtered.effort.append(self.current_joint_state.effort[i])

        robot_state.joint_state = filtered
        return robot_state


#    def build_seed_robot_state(self) -> RobotState:
#        robot_state = RobotState()
#
#        if self.current_joint_state is not None:
#            robot_state.joint_state = self.current_joint_state
#        return robot_state
        

    def call_compute_ik(self, x: float, y: float, z: float,
                        a: float, t: float, g: float,
                        timeout_sec: float = 2.0) -> Optional[JointState]:
        req = GetPositionIK.Request()

        req.ik_request.group_name = self.group_name
        req.ik_request.robot_state = self.build_seed_robot_state()
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = int(timeout_sec)
        req.ik_request.timeout.nanosec = int((timeout_sec - int(timeout_sec)) * 1e9)

        req.ik_request.pose_stamped = self.build_pose_stamped(x, y, z, a, t, g)
        req.ik_request.ik_link_name = self.ik_link_name

        future = self.ik_client.call_async(req)

        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.1)

        if not future.done():
            self.get_logger().error("IK service call did not complete")
            return None

        result = future.result()
        if result is None:
            self.get_logger().error("IK service returned no result")
            return None

        if result.error_code.val != 1:
            self.get_logger().error(f"IK failed, MoveIt error code: {result.error_code.val}")
            return None

        return result.solution.joint_state

    def extract_arm_positions(self, joint_state: JointState) -> Optional[List[float]]:
        joint_map = {
            name: pos for name, pos in zip(joint_state.name, joint_state.position)
        }

        missing = [j for j in self.arm_joints if j not in joint_map]
        if missing:
            self.get_logger().error(f"IK solution missing joints: {missing}")
            self.get_logger().error(f"Returned joints: {list(joint_map.keys())}")
            return None

        return [joint_map[j] for j in self.arm_joints]

    def send_trajectory(self, positions: List[float], duration_sec: float = 2.0) -> bool:
        goal_msg = FollowJointTrajectory.Goal()

        traj = JointTrajectory()
        traj.joint_names = list(self.arm_joints)

        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.velocities = [0.0] * len(positions)
        point.accelerations = [0.0] * len(positions)

        point.time_from_start = Duration()
        point.time_from_start.sec = int(duration_sec)
        point.time_from_start.nanosec = int((duration_sec - int(duration_sec)) * 1e9)

        traj.points.append(point)
        goal_msg.trajectory = traj

        send_future = self.traj_client.send_goal_async(goal_msg)

        while rclpy.ok() and not send_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)

        if not send_future.done():
            self.get_logger().error("Trajectory goal send did not complete")
            return False

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error("Trajectory goal was rejected")
            return False

        self.get_logger().info("Trajectory goal accepted")

        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)

        if not result_future.done():
            self.get_logger().error("Trajectory execution did not complete")
            return False

        result = result_future.result()
        status = result.status

        # action status 4 == succeeded in practice, but we just print it
        self.get_logger().info(f"Trajectory finished with action status: {status}")
        return True

    def print_current_joint_positions(self):
        joint_map = self.get_current_joint_map()
        if not joint_map:
            self.get_logger().warn("No joint state received yet")
            return

        msg = []
        for name in self.arm_joints:
            if name in joint_map:
                msg.append(f"{name}={joint_map[name]:.4f}")
        self.get_logger().info("Current joints: " + ", ".join(msg))

    def move_to_pose_goal(self, x: float, y: float, z: float,
                          a: float, t: float, g: float,
                          move_duration_sec: float = 2.0) -> bool:
        self.get_logger().info(
            f"Target pose: x={x:.3f}, y={y:.3f}, z={z:.3f}, "
            f"roll={a:.3f}, pitch={t:.3f}, yaw={g:.3f}"
        )

        ik_joint_state = self.call_compute_ik(x, y, z, a, t, g)
        if ik_joint_state is None:
            return False

        positions = self.extract_arm_positions(ik_joint_state)
        if positions is None:
            return False

        self.get_logger().info(
            "IK solution: " +
            ", ".join(f"{j}={p:.4f}" for j, p in zip(self.arm_joints, positions))
        )

        return self.send_trajectory(positions, duration_sec=move_duration_sec)


def main(args=None):
    rclpy.init(args=args)
    node = OpenManipulatorXIKClient()

    if not node.wait_for_joint_states():
        node.get_logger().warn("No /joint_states received yet; continuing anyway")

    # Usage:
    # ros2 run <pkg> <node> x y z roll pitch yaw
    # Example:
    # ros2 run atr_moveit_basic open_manipulator_x_ik_client 0.20 0.00 0.15 0.0 0.0 0.0

    if len(sys.argv) == 7:
        try:
            x = float(sys.argv[1])
            y = float(sys.argv[2])
            z = float(sys.argv[3])
            a = float(sys.argv[4])
            t = float(sys.argv[5])
            g = float(sys.argv[6])

            ok = node.move_to_pose_goal(x, y, z, a, t, g)
            if not ok:
                node.get_logger().error("Move failed")
        except ValueError:
            node.get_logger().error(
                "Usage: ros2 run <pkg> <node> x y z roll pitch yaw"
            )
    else:
        node.get_logger().info("No CLI args given, running demo pose")
        node.move_to_pose_goal(0.20, 0.00, 0.15, 0.0, 0.0, 0.0)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
