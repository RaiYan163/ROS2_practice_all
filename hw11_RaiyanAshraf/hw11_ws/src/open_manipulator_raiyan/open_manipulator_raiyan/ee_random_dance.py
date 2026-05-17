#!/usr/bin/env python3
#
# Random Dance: generate 5 random reachable EE poses and loop through them.
# Keys: p=play (generate new poses + start loop), s=stop, q=quit
# Package: open_manipulator_raiyan

import random
import select
import sys
import termios
import threading
import tty
from typing import List, Optional, Tuple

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

Pose7 = Tuple[float, float, float, float, float, float, float]

# Workspace bounds for random pose generation
WS_X_MIN, WS_X_MAX = 0.05, 0.35
WS_Y_MIN, WS_Y_MAX = -0.20, 0.20
WS_Z_MIN, WS_Z_MAX = 0.02, 0.30

# Perturbation range from initial pose (larger = more dynamic dance)
PERTURB_XY = 0.10
PERTURB_Z = 0.08


class EERandomDance(Node):

    def __init__(self):
        super().__init__('ee_random_dance')

        self.declare_parameter('parent_frame', 'world')
        self.declare_parameter('child_frame', 'end_effector_link')
        self.declare_parameter('tf_lookup_timeout_sec', 1.0)
        self.declare_parameter('move_duration_sec', 2.0)
        self.declare_parameter('ik_timeout_sec', 2.0)
        self.declare_parameter('num_poses', 5)
        self.declare_parameter('max_ik_attempts', 10)
        traj_default = '/arm_controller/follow_joint_trajectory'
        self.declare_parameter('trajectory_action', traj_default)

        self._parent = str(self.get_parameter('parent_frame').value)
        self._child = str(self.get_parameter('child_frame').value)
        self._tf_timeout = float(self.get_parameter('tf_lookup_timeout_sec').value)
        self._move_duration = float(self.get_parameter('move_duration_sec').value)
        self._ik_timeout = float(self.get_parameter('ik_timeout_sec').value)
        self._num_poses = int(self.get_parameter('num_poses').value)
        self._max_ik_attempts = int(self.get_parameter('max_ik_attempts').value)

        self.group_name = 'arm'
        self.ik_link_name = 'end_effector_link'
        self.arm_joints = ['joint1', 'joint2', 'joint3', 'joint4']

        self.current_joint_state: Optional[JointState] = None
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10
        )

        self._tf_buffer = Buffer(cache_time=rclpy.duration.Duration(seconds=10.0))
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=True)

        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        traj_act = str(self.get_parameter('trajectory_action').value)
        self.traj_client = ActionClient(self, FollowJointTrajectory, traj_act)

        self._running = True
        self._play_requested = False
        self._stop_requested = False
        self._dancing = False

        self.get_logger().info(
            'Random Dance: p=play (generate+loop), s=stop, q=quit'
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

    def pose_stamped_from_tuple(self, pose: Pose7, frame_id: str) -> PoseStamped:
        x, y, z, qx, qy, qz, qw = pose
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
            return None
        result = fut.result()
        if result is None or result.error_code.val != 1:
            return None
        return result.solution.joint_state

    def extract_arm_positions(self, joint_state: JointState) -> Optional[List[float]]:
        joint_map = dict(zip(joint_state.name, joint_state.position))
        missing = [j for j in self.arm_joints if j not in joint_map]
        if missing:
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
            if self._stop_requested:
                return False
        if not send_future.done():
            return False
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            return False

        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._stop_requested:
                return False
        if not result_future.done():
            return False
        result = result_future.result()
        status = result.status if result is not None else -1
        return status == GoalStatus.STATUS_SUCCEEDED

    def move_to_pose(self, pose: Pose7) -> bool:
        ps = self.pose_stamped_from_tuple(pose, self._parent)
        ik_js = self.call_compute_ik(ps)
        if ik_js is None:
            return False
        positions = self.extract_arm_positions(ik_js)
        if positions is None:
            return False
        return self.send_trajectory(positions, self._move_duration)

    def lookup_current_ee(self) -> Optional[Pose7]:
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

    def generate_random_pose(self, initial: Pose7) -> Pose7:
        """Generate a random pose by perturbing initial, clamped to workspace."""
        x = initial[0] + random.uniform(-PERTURB_XY, PERTURB_XY)
        y = initial[1] + random.uniform(-PERTURB_XY, PERTURB_XY)
        z = initial[2] + random.uniform(-PERTURB_Z, PERTURB_Z)
        x = max(WS_X_MIN, min(WS_X_MAX, x))
        y = max(WS_Y_MIN, min(WS_Y_MAX, y))
        z = max(WS_Z_MIN, min(WS_Z_MAX, z))
        return (x, y, z, initial[3], initial[4], initial[5], initial[6])

    def generate_reachable_poses(self, initial: Pose7, count: int) -> List[Pose7]:
        """Generate `count` reachable random poses validated by IK."""
        poses: List[Pose7] = []
        for i in range(count):
            for attempt in range(self._max_ik_attempts):
                candidate = self.generate_random_pose(initial)
                ps = self.pose_stamped_from_tuple(candidate, self._parent)
                if self.call_compute_ik(ps) is not None:
                    poses.append(candidate)
                    self.get_logger().info(
                        f'Pose {i+1}/{count} generated: '
                        f'({candidate[0]:.3f}, {candidate[1]:.3f}, {candidate[2]:.3f})'
                    )
                    break
            else:
                self.get_logger().warn(
                    f'Could not generate reachable pose {i+1} after '
                    f'{self._max_ik_attempts} attempts'
                )
        return poses

    def run_dance(self):
        if self._dancing:
            self.get_logger().warn('Already dancing')
            return
        if not self._wait_servers():
            return

        initial = self.lookup_current_ee()
        if initial is None:
            self.get_logger().error('Cannot get current EE pose')
            return

        self.get_logger().info('Generating random poses...')
        poses = self.generate_reachable_poses(initial, self._num_poses)
        if len(poses) < self._num_poses:
            self.get_logger().error(
                f'Only generated {len(poses)}/{self._num_poses} poses; aborting'
            )
            return

        self._dancing = True
        self._stop_requested = False
        loop_count = 0

        self.get_logger().info('Starting dance loop (press s to stop)...')
        try:
            while not self._stop_requested and rclpy.ok():
                loop_count += 1
                self.get_logger().info(f'--- Loop {loop_count} ---')

                for i, pose in enumerate(poses):
                    if self._stop_requested:
                        break
                    self.get_logger().info(f'Moving to pose {i+1}/{len(poses)}')
                    if not self.move_to_pose(pose):
                        if self._stop_requested:
                            break
                        self.get_logger().warn(f'Failed to reach pose {i+1}')

                if self._stop_requested:
                    break

                self.get_logger().info('Returning to initial pose')
                if not self.move_to_pose(initial):
                    if self._stop_requested:
                        break
                    self.get_logger().warn('Failed to return to initial')

        finally:
            self._dancing = False
            self.get_logger().info('Dance stopped')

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
                    if not self._dancing:
                        self._play_requested = True
                    else:
                        self.get_logger().info('Already dancing; press s to stop')
                elif c in ('s', 'S'):
                    if self._dancing:
                        self.get_logger().info('Stop requested')
                        self._stop_requested = True
                    else:
                        self.get_logger().info('Not dancing')
                elif c in ('q', 'Q'):
                    self.get_logger().info('Quit (q)')
                    self._stop_requested = True
                    self._running = False
                    break
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main(args=None):
    rclpy.init(args=args)
    node = EERandomDance()
    try:
        while rclpy.ok() and node._running:
            if node._play_requested:
                node._play_requested = False
                node.run_dance()
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_requested = True
        node._running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
