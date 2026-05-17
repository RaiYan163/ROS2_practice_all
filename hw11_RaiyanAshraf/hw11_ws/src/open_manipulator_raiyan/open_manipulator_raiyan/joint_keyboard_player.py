#!/usr/bin/env python3
#
# Play back joint motion YAML (from joint_keyboard_recorder). Keys: p=play, q=quit
# Package: open_manipulator_raiyan

import os
import select
import sys
import termios
import threading
import tty

from control_msgs.action import GripperCommand
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from trajectory_msgs.msg import JointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

from . import motion_storage as ms


class JointKeyboardPlayer(Node):

    def __init__(self):
        super().__init__('joint_keyboard_player')

        default_in = os.path.join(
            os.path.expanduser('~'),
            '.ros',
            'open_manipulator_raiyan',
            'recordings',
            'motion.yaml',
        )
        self.declare_parameter('recording_file', default_in)
        self.declare_parameter('playback_finish_margin_sec', 0.45)

        self._path = str(self.get_parameter('recording_file').value)
        self._margin = float(self.get_parameter('playback_finish_margin_sec').value)

        self.arm_joint_names = list(ms.ARM_JOINT_NAMES)
        self._playing = False
        self._playback_timers = []
        self._running = True
        self._play_requested = False

        self.arm_publisher = self.create_publisher(
            JointTrajectory, '/arm_controller/joint_trajectory', 10
        )
        self.gripper_client = ActionClient(
            self, GripperCommand, '/gripper_controller/gripper_cmd'
        )

        self.get_logger().info(
            f'Joint player: recording_file={self._path} — press p=play, q=quit'
        )

        self._kbd_thread = threading.Thread(target=self._keyboard_loop, daemon=True)
        self._kbd_thread.start()

    def _cleanup_timers(self):
        for t in self._playback_timers:
            try:
                t.cancel()
            except Exception:
                pass
        self._playback_timers.clear()

    def _schedule_once(self, delay_sec: float, fn):
        holder = {}

        def cb():
            try:
                fn()
            finally:
                th = holder.get('timer')
                if th is not None:
                    try:
                        th.cancel()
                    except Exception:
                        pass
                    if th in self._playback_timers:
                        self._playback_timers.remove(th)

        delay_sec = max(1e-3, float(delay_sec))
        holder['timer'] = self.create_timer(delay_sec, cb)
        self._playback_timers.append(holder['timer'])

    def _send_gripper(self, pos: float):
        if not self.gripper_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn('Gripper action server not available')
            return
        goal = GripperCommand.Goal()
        goal.command.position = pos
        goal.command.max_effort = 10.0
        fut = self.gripper_client.send_goal_async(goal)
        fut.add_done_callback(self._grip_cb)

    def _grip_cb(self, fut):
        try:
            h = fut.result()
            if not h.accepted:
                self.get_logger().warn('Gripper goal rejected')
        except Exception as e:
            self.get_logger().error(str(e))

    def _play(self):
        if self._playing:
            self.get_logger().warn('Already playing')
            return
        if not os.path.isfile(self._path):
            self.get_logger().error(f'Missing file: {self._path}')
            return

        wps = ms.load_motion(self._path)
        if len(wps) < 2:
            self.get_logger().error('Recording needs at least 2 waypoints')
            return

        self._playing = True
        self._cleanup_timers()

        t0 = float(wps[0]['time_from_start_sec'])
        norm = []
        for w in wps:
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

        for w in norm:
            tfs = float(w['time_from_start_sec'])
            g = float(w['gripper'])
            if tfs <= 1e-6:
                self._send_gripper(g)
            else:
                self._schedule_once(
                    tfs, lambda gg=g: self._send_gripper(gg)
                )

        last_t = float(norm[-1]['time_from_start_sec'])
        total = last_t + self._margin

        def done():
            self._playing = False
            self._cleanup_timers()
            self.get_logger().info('Playback finished')

        self._schedule_once(total, done)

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
                if c == 'p' or c == 'P':
                    self._play_requested = True
                elif c == 'q' or c == 'Q':
                    self.get_logger().info('Quit (q)')
                    self._running = False
                    break
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main(args=None):
    rclpy.init(args=args)
    node = JointKeyboardPlayer()
    try:
        while rclpy.ok() and node._running:
            if node._play_requested:
                node._play_requested = False
                node._play()
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node._running = False
        node._cleanup_timers()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
