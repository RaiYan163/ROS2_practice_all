#!/usr/bin/env python3
"""Play recorded motion in forward-reverse loop. Keys: p=play, s=stop, q=quit."""

import os
import select
import sys
import termios
import threading
import time
import tty

from control_msgs.action import GripperCommand
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from . import motion_storage as ms


class MotionLoopPlayer(Node):
    """Node to play recorded motion in a forward-reverse loop."""

    def __init__(self):
        """Initialize the player node."""
        super().__init__('motion_loop_player')

        default_in = os.path.join(
            os.path.expanduser('~'),
            '.ros',
            'open_manipulator_raiyan',
            'recordings',
            'loop_motion.yaml',
        )
        self.declare_parameter('recording_file', default_in)
        self.declare_parameter('pause_between_cycles_sec', 2.0)
        self.declare_parameter('playback_finish_margin_sec', 0.5)

        self._path = str(self.get_parameter('recording_file').value)
        self._pause_sec = float(self.get_parameter('pause_between_cycles_sec').value)
        self._margin = float(self.get_parameter('playback_finish_margin_sec').value)

        self.arm_joint_names = list(ms.ARM_JOINT_NAMES)
        self._playing = False
        self._stop_requested = False
        self._running = True

        self.arm_publisher = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10
        )
        self.gripper_client = ActionClient(
            self, GripperCommand, '/gripper_controller/gripper_cmd'
        )

        self.get_logger().info('=== Motion Loop Player ===')
        self.get_logger().info('Keys: p=play loop, s=stop loop, q=quit')
        self.get_logger().info(f'Recording: {self._path}')
        self.get_logger().info(f'Pause between cycles: {self._pause_sec}s')
        self.get_logger().info('==========================')

        self._kbd_thread = threading.Thread(target=self._keyboard_loop, daemon=True)
        self._kbd_thread.start()

    def _reverse_trajectory(self, waypoints):
        """Reverse the trajectory: last waypoint first, with adjusted times."""
        if not waypoints:
            return []
        total_time = waypoints[-1]['time_from_start_sec']
        reversed_wps = []
        for wp in reversed(waypoints):
            new_wp = dict(wp)
            new_wp['time_from_start_sec'] = total_time - wp['time_from_start_sec']
            reversed_wps.append(new_wp)
        return reversed_wps

    def _send_gripper(self, pos: float):
        """Send gripper command."""
        if not self.gripper_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('Gripper action server not available')
            return
        goal = GripperCommand.Goal()
        goal.command.position = pos
        goal.command.max_effort = 10.0
        self.gripper_client.send_goal_async(goal)

    def _play_trajectory(self, waypoints, direction_name):
        """Play a trajectory and wait for completion."""
        if not waypoints:
            return
        if self._stop_requested:
            return

        self.get_logger().info(f'Playing {direction_name}...')

        t0 = float(waypoints[0]['time_from_start_sec'])
        norm = []
        for w in waypoints:
            wc = dict(w)
            wc['time_from_start_sec'] = float(w['time_from_start_sec']) - t0
            norm.append(wc)

        msg = JointTrajectory()
        msg.joint_names = list(self.arm_joint_names)
        for w in norm:
            p = JointTrajectoryPoint()
            p.positions = [float(x) for x in w['positions_arm']]
            tfs = float(w['time_from_start_sec'])
            p.time_from_start.sec = int(tfs)
            p.time_from_start.nanosec = int(round((tfs - int(tfs)) * 1e9))
            msg.points.append(p)
        self.arm_publisher.publish(msg)

        gripper_times = []
        for w in norm:
            gripper_times.append((float(w['time_from_start_sec']), float(w['gripper'])))

        start_time = time.time()
        last_gripper_idx = -1

        total_duration = norm[-1]['time_from_start_sec'] + self._margin

        while not self._stop_requested:
            elapsed = time.time() - start_time
            if elapsed >= total_duration:
                break

            for i, (t, g) in enumerate(gripper_times):
                if i > last_gripper_idx and elapsed >= t:
                    self._send_gripper(g)
                    last_gripper_idx = i

            time.sleep(0.05)

        self.get_logger().info(f'{direction_name} complete')

    def _wait_with_check(self, duration_sec):
        """Wait for duration, checking for stop request."""
        self.get_logger().info(f'Waiting {duration_sec}s...')
        start = time.time()
        while not self._stop_requested and (time.time() - start) < duration_sec:
            time.sleep(0.1)

    def _play_loop(self):
        """Execute the forward-reverse loop."""
        if self._playing:
            self.get_logger().warn('Already playing')
            return
        if not os.path.isfile(self._path):
            self.get_logger().error(f'Recording not found: {self._path}')
            return

        wps = ms.load_motion(self._path)
        if len(wps) < 2:
            self.get_logger().error('Recording needs at least 2 waypoints')
            return

        self._playing = True
        self._stop_requested = False
        self.get_logger().info('Loop STARTED')

        forward = wps
        reverse = self._reverse_trajectory(wps)

        self._play_trajectory(reverse, 'REVERSE (B->A)')

        while not self._stop_requested:
            self._play_trajectory(forward, 'FORWARD (A->B)')
            if self._stop_requested:
                break

            self._wait_with_check(self._pause_sec)
            if self._stop_requested:
                break

            self._play_trajectory(reverse, 'REVERSE (B->A)')
            if self._stop_requested:
                break

            self._wait_with_check(self._pause_sec)

        self._playing = False
        self.get_logger().info('Loop STOPPED')

    def _keyboard_loop(self):
        """Handle keyboard input in a separate thread."""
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
                    if not self._playing:
                        threading.Thread(
                            target=self._play_loop, daemon=True
                        ).start()
                    else:
                        self.get_logger().info('Already playing, press s to stop')
                elif c in ('s', 'S'):
                    if self._playing:
                        self.get_logger().info('Stop requested...')
                        self._stop_requested = True
                    else:
                        self.get_logger().info('Not playing')
                elif c in ('q', 'Q'):
                    self.get_logger().info('Quitting (q)')
                    self._stop_requested = True
                    self._running = False
                    break
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main(args=None):
    """Entry point for motion_loop_player node."""
    rclpy.init(args=args)
    node = MotionLoopPlayer()
    try:
        while rclpy.ok() and node._running:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_requested = True
        node._running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
