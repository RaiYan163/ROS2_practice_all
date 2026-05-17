#!/usr/bin/env python3
"""Record joint-space motion for loop playback. Keys: r=start, s=stop+save, q=quit."""

import os
import select
import sys
import termios
import threading
import tty

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from . import motion_storage as ms


ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER_JOINT = 'gripper_left_joint'


class MotionLoopRecorder(Node):
    """Node to record joint motion for loop playback."""

    def __init__(self):
        """Initialize the recorder node."""
        super().__init__('motion_loop_recorder')

        default_out = os.path.join(
            os.path.expanduser('~'),
            '.ros',
            'open_manipulator_raiyan',
            'recordings',
            'loop_motion.yaml',
        )
        self.declare_parameter('output_file', default_out)
        self.declare_parameter('sample_rate_hz', 20.0)

        self._output_file = str(self.get_parameter('output_file').value)
        self._rate_hz = float(self.get_parameter('sample_rate_hz').value)
        self._min_interval = 1.0 / max(1.0, self._rate_hz)

        self._recording = False
        self._buffer = []
        self._t0 = None
        self._last_sample_time = None
        self._lock = threading.Lock()
        self._running = True

        self._joint_sub = self.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10
        )

        os.makedirs(os.path.dirname(self._output_file), exist_ok=True)

        self.get_logger().info('=== Motion Loop Recorder ===')
        self.get_logger().info('Keys: r=start recording, s=stop & save, q=quit')
        self.get_logger().info(f'Output: {self._output_file}')
        self.get_logger().info('============================')

        self._kbd_thread = threading.Thread(target=self._keyboard_loop, daemon=True)
        self._kbd_thread.start()

    def _extract(self, msg: JointState):
        """Return arm and gripper positions from JointState message."""
        arm = []
        for jn in ARM_JOINTS:
            if jn not in msg.name:
                return None, None
            arm.append(float(msg.position[msg.name.index(jn)]))
        if GRIPPER_JOINT not in msg.name:
            return None, None
        g = float(msg.position[msg.name.index(GRIPPER_JOINT)])
        return arm, g

    def _joint_cb(self, msg: JointState):
        """Handle joint state messages."""
        with self._lock:
            if not self._recording:
                return
            arm, g = self._extract(msg)
            if arm is None:
                return
            now = self.get_clock().now()
            if self._last_sample_time is not None:
                dt = (now - self._last_sample_time).nanoseconds * 1e-9
                if dt < self._min_interval:
                    return
            self._last_sample_time = now
            if self._t0 is None:
                self._t0 = now
            t_sec = (now - self._t0).nanoseconds * 1e-9
            self._buffer.append({
                'positions_arm': arm,
                'gripper': g,
                'time_from_start_sec': float(t_sec),
            })

    def _save(self):
        """Save recorded motion to YAML file."""
        with self._lock:
            buf = list(self._buffer)
        if len(buf) < 2:
            self.get_logger().warn(
                'Need at least 2 samples. Move the arm longer or raise sample rate.'
            )
            return
        t0 = buf[0]['time_from_start_sec']
        for w in buf:
            w['time_from_start_sec'] = float(w['time_from_start_sec'] - t0)
        ms.save_motion(self._output_file, buf, slot=0)
        self.get_logger().info(f'Saved {len(buf)} waypoints -> {self._output_file}')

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
                if c in ('r', 'R'):
                    with self._lock:
                        self._recording = True
                        self._buffer.clear()
                        self._t0 = None
                        self._last_sample_time = None
                    self.get_logger().info('Recording STARTED (r)')
                elif c in ('s', 'S'):
                    with self._lock:
                        self._recording = False
                    self.get_logger().info('Recording STOPPED, saving... (s)')
                    self._save()
                elif c in ('q', 'Q'):
                    self.get_logger().info('Quitting (q)')
                    self._running = False
                    break
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main(args=None):
    """Entry point for motion_loop_recorder node."""
    rclpy.init(args=args)
    node = MotionLoopRecorder()
    try:
        while rclpy.ok() and node._running:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node._running = False
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
