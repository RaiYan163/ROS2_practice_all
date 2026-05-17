#!/usr/bin/env python3
#
# Play back EE pose sequence from YAML: /compute_ik + /arm_controller/follow_joint_trajectory
# (same pattern as homework open_maniplator_x_test_moveit.py)
# Keys: p=play sequence, q=quit
# Package: open_manipulator_raiyan

import math
import os
import select
import sys
import termios
import threading
import tty
from typing import Dict, List, Optional, Tuple

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetPositionIK
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import ee_pose_storage as eps

Pose7 = Tuple[float, float, float, float, float, float, float]


def _quat_normalize(q: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return 0.0, 0.0, 0.0, 1.0
    return x / n, y / n, z / n, w / n


def _pose_close(
    a: Pose7,
    b: Pose7,
    pos_tol: float,
    ori_tol_rad: float,
) -> bool:
    """Return True if two poses are within position and orientation tolerances."""
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    dz = a[2] - b[2]
    if math.sqrt(dx * dx + dy * dy + dz * dz) > pos_tol:
        return False
    qa = _quat_normalize((a[3], a[4], a[5], a[6]))
    qb = _quat_normalize((b[3], b[4], b[5], b[6]))
    dot = abs(qa[0] * qb[0] + qa[1] * qb[1] + qa[2] * qb[2] + qa[3] * qb[3])
    dot = min(1.0, max(0.0, dot))
    ang = 2.0 * math.acos(dot)
    return ang <= ori_tol_rad


class EEPosePlayer(Node):

    def __init__(self):
        super().__init__('ee_pose_player')

        self.declare_parameter('sequence_file', eps.default_sequence_path())
        self.declare_parameter('parent_frame', 'world')
        self.declare_parameter('child_frame', 'end_effector_link')
        self.declare_parameter('tf_lookup_timeout_sec', 1.0)
        self.declare_parameter('position_tolerance', 0.02)
        self.declare_parameter('orientation_tolerance_deg', 3.0)
        self.declare_parameter('move_duration_sec', 3.0)
        self.declare_parameter('ik_timeout_sec', 2.0)
        self.declare_parameter('ik_service', '/compute_ik')
        self.declare_parameter('trajectory_action', '/arm_controller/follow_joint_trajectory')

        self._path = str(self.get_parameter('sequence_file').value)
        self._parent = str(self.get_parameter('parent_frame').value)
        self._child = str(self.get_parameter('child_frame').value)
        self._tf_timeout = float(self.get_parameter('tf_lookup_timeout_sec').value)
        self._pos_tol = float(self.get_parameter('position_tolerance').value)
        ori_deg = float(self.get_parameter('orientation_tolerance_deg').value)
        self._ori_tol = math.radians(ori_deg)
        self._move_duration = float(self.get_parameter('move_duration_sec').value)
        self._ik_timeout = float(self.get_parameter('ik_timeout_sec').value)

        self.group_name = 'arm'
        self.ik_link_name = 'end_effector_link'
        self.arm_joints = ['joint1', 'joint2', 'joint3', 'joint4']

        self.current_joint_state: Optional[JointState] = None
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10
        )

        self._tf_buffer = Buffer(cache_time=rclpy.duration.Duration(seconds=10.0))
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=True)

        ik_srv = str(self.get_parameter('ik_service').value)
        traj_act = str(self.get_parameter('trajectory_action').value)
        self.ik_client = self.create_client(GetPositionIK, ik_srv)
        self.traj_client = ActionClient(self, FollowJointTrajectory, traj_act)

        self._running = True
        self._play_requested = False
        self._playing = False

        self.get_logger().info(
            f'EE player: sequence_file={self._path} — press p=play, q=quit'
        )

        self._kbd_thread = threading.Thread(target=self._keyboard_loop, daemon=True)
        self._kbd_thread.start()

    def _joint_cb(self, msg: JointState):
        self.current_joint_state = msg

    def _wait_servers(self) -> bool:
        self.get_logger().info('Waiting for IK service...')
        if not self.ik_client.wait_for_service(timeout_sec=30.0):
            self.get_logger().error('IK service not available')
            return False
        self.get_logger().info('Waiting for trajectory action...')
        if not self.traj_client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('Trajectory action not available')
            return False
        return True

    def get_current_joint_map(self) -> Dict[str, float]:
        if self.current_joint_state is None:
            return {}
        return dict(
            zip(
                self.current_joint_state.name,
                self.current_joint_state.position,
            )
        )

    def build_seed_robot_state(self) -> RobotState:
        robot_state = RobotState()
        if self.current_joint_state is None:
            return robot_state
        keep = {'joint1', 'joint2', 'joint3', 'joint4'}
        filtered = JointState()
        filtered.header = self.current_joint_state.header
        filtered.name = []
        filtered.position = []
        for i, name in enumerate(self.current_joint_state.name):
            if name not in keep:
                continue
            filtered.name.append(name)
            if i < len(self.current_joint_state.position):
                filtered.position.append(self.current_joint_state.position[i])
        robot_state.joint_state = filtered
        return robot_state

    def pose_stamped_from_xyz_quat(
        self,
        x: float,
        y: float,
        z: float,
        qx: float,
        qy: float,
        qz: float,
        qw: float,
        frame_id: str,
    ) -> PoseStamped:
        ps = PoseStamped()
        ps.header.frame_id = frame_id
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.position.z = float(z)
        ps.pose.orientation.x = float(qx)
        ps.pose.orientation.y = float(qy)
        ps.pose.orientation.z = float(qz)
        ps.pose.orientation.w = float(qw)
        return ps

    def call_compute_ik(self, pose_stamped: PoseStamped) -> Optional[JointState]:
        req = GetPositionIK.Request()
        req.ik_request.group_name = self.group_name
        req.ik_request.robot_state = self.build_seed_robot_state()
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.sec = int(self._ik_timeout)
        req.ik_request.timeout.nanosec = int(
            (self._ik_timeout - int(self._ik_timeout)) * 1e9
        )
        req.ik_request.pose_stamped = pose_stamped
        req.ik_request.ik_link_name = self.ik_link_name

        fut = self.ik_client.call_async(req)
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        if not fut.done():
            self.get_logger().error('IK service call did not complete')
            return None
        result = fut.result()
        if result is None:
            self.get_logger().error('IK returned no result')
            return None
        if result.error_code.val != 1:
            self.get_logger().error(
                f'IK failed, MoveIt error code: {result.error_code.val}'
            )
            return None
        return result.solution.joint_state

    def extract_arm_positions(self, joint_state: JointState) -> Optional[List[float]]:
        joint_map = dict(zip(joint_state.name, joint_state.position))
        missing = [j for j in self.arm_joints if j not in joint_map]
        if missing:
            self.get_logger().error(f'IK solution missing joints: {missing}')
            return None
        return [joint_map[j] for j in self.arm_joints]

    def send_trajectory(self, positions: List[float], duration_sec: float) -> bool:
        goal_msg = FollowJointTrajectory.Goal()
        traj = JointTrajectory()
        traj.joint_names = list(self.arm_joints)
        point = JointTrajectoryPoint()
        point.positions = list(positions)
        point.velocities = [0.0] * len(positions)
        point.accelerations = [0.0] * len(positions)
        point.time_from_start = Duration()
        point.time_from_start.sec = int(duration_sec)
        point.time_from_start.nanosec = int(
            (duration_sec - int(duration_sec)) * 1e9
        )
        traj.points.append(point)
        goal_msg.trajectory = traj

        send_future = self.traj_client.send_goal_async(goal_msg)
        while rclpy.ok() and not send_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        if not send_future.done():
            self.get_logger().error('Trajectory send did not complete')
            return False
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Trajectory goal rejected')
            return False

        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        if not result_future.done():
            self.get_logger().error('Trajectory execution did not complete')
            return False
        result = result_future.result()
        status = result.status if result is not None else -1
        ok = status == GoalStatus.STATUS_SUCCEEDED
        self.get_logger().info(f'Trajectory finished, status={status}')
        return ok

    def move_to_pose_tuple(self, pose: Pose7, frame_id: str) -> bool:
        x, y, z, qx, qy, qz, qw = pose
        ps = self.pose_stamped_from_xyz_quat(x, y, z, qx, qy, qz, qw, frame_id)
        self.get_logger().info(
            f'Target: pos=({x:.4f},{y:.4f},{z:.4f}) quat=({qx:.3f},{qy:.3f},{qz:.3f},{qw:.3f})'
        )
        ik_js = self.call_compute_ik(ps)
        if ik_js is None:
            return False
        positions = self.extract_arm_positions(ik_js)
        if positions is None:
            return False
        return self.send_trajectory(positions, self._move_duration)

    def lookup_current_ee_tuple(self) -> Optional[Pose7]:
        try:
            t = self._tf_buffer.lookup_transform(
                self._parent,
                self._child,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=self._tf_timeout),
            )
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed: {e}')
            return None
        tr = t.transform.translation
        q = t.transform.rotation
        return (tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w)

    def play_sequence(self):
        if self._playing:
            self.get_logger().warn('Already playing')
            return
        if not os.path.isfile(self._path):
            self.get_logger().error(f'Missing file: {self._path}')
            return
        if not self._wait_servers():
            return

        try:
            frame_id, initial, targets = eps.load_sequence(self._path)
        except Exception as e:
            self.get_logger().error(f'Failed to load YAML: {e}')
            return

        self._playing = True
        try:
            init_t = eps.pose_from_dict(initial)

            cur = self.lookup_current_ee_tuple()
            if cur is None:
                self.get_logger().error('No current EE pose from TF; abort')
                return
            if not _pose_close(cur, init_t, self._pos_tol, self._ori_tol):
                self.get_logger().info('Moving to initial pose...')
                if not self.move_to_pose_tuple(init_t, frame_id):
                    self.get_logger().error('Failed to reach initial pose')
                    return
            else:
                self.get_logger().info('Already at initial pose (within tolerance)')

            for i, tg in enumerate(targets):
                self.get_logger().info(f'Target {i + 1}/{len(targets)}')
                pt = eps.pose_from_dict(tg)
                if not self.move_to_pose_tuple(pt, frame_id):
                    self.get_logger().error(f'Failed at target {i + 1}')
                    return

            self.get_logger().info('Playback finished successfully')
        finally:
            self._playing = False

    def _keyboard_loop(self):
        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setcbreak(fd)
            while self._running and rclpy.ok():
                rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
                if not rlist:
                    continue
                c = sys.stdin.read(1)
                if c in ('p', 'P'):
                    self._play_requested = True
                elif c in ('q', 'Q'):
                    self.get_logger().info('Quit (q)')
                    self._running = False
                    break
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main(args=None):
    rclpy.init(args=args)
    node = EEPosePlayer()
    try:
        while rclpy.ok() and node._running:
            if node._play_requested:
                node._play_requested = False
                node.play_sequence()
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node._running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
