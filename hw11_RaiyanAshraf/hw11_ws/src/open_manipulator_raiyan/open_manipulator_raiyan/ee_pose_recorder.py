#!/usr/bin/env python3
#
# Record Cartesian EE poses (world -> end_effector_link) via tf2.
# Keys: i=initial (+ clear targets), t=append target, r=reset, s=save YAML, q=quit
# Package: open_manipulator_raiyan

import select
import sys
import termios
import threading
import tty

import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

from . import ee_pose_storage as eps


class EEPoseRecorder(Node):

    def __init__(self):
        super().__init__('ee_pose_recorder')

        self.declare_parameter('output_file', eps.default_sequence_path())
        self.declare_parameter('parent_frame', 'world')
        self.declare_parameter('child_frame', 'end_effector_link')
        self.declare_parameter('tf_lookup_timeout_sec', 1.0)

        self._output_file = str(self.get_parameter('output_file').value)
        self._parent = str(self.get_parameter('parent_frame').value)
        self._child = str(self.get_parameter('child_frame').value)
        self._tf_timeout = float(self.get_parameter('tf_lookup_timeout_sec').value)

        self._lock = threading.Lock()
        self._initial = None  # dict pose
        self._targets = []  # list of pose dicts
        self._running = True

        self._tf_buffer = Buffer(cache_time=rclpy.duration.Duration(seconds=10.0))
        self._tf_listener = TransformListener(self._tf_buffer, self, spin_thread=True)

        self.get_logger().info(
            'EE recorder: i=initial (clears targets), t=target, '
            'r=reset, s=save, q=quit'
        )
        self.get_logger().info(f'TF: {self._parent} -> {self._child}, file: {self._output_file}')

        self._kbd_thread = threading.Thread(target=self._keyboard_loop, daemon=True)
        self._kbd_thread.start()

    def _lookup_pose(self):
        try:
            when = rclpy.time.Time()
            t = self._tf_buffer.lookup_transform(
                self._parent,
                self._child,
                when,
                timeout=rclpy.duration.Duration(seconds=self._tf_timeout),
            )
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed: {e}')
            return None
        tr = t.transform.translation
        q = t.transform.rotation
        return eps.pose_dict(tr.x, tr.y, tr.z, q.x, q.y, q.z, q.w)

    def _save(self):
        with self._lock:
            init = self._initial
            tgts = list(self._targets)
        if init is None:
            self.get_logger().warn('No initial pose (press i first); not saving')
            return
        eps.save_sequence(self._output_file, self._parent, init, tgts)
        self.get_logger().info(
            f'Saved initial + {len(tgts)} target(s) -> {self._output_file}'
        )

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
                if c in ('i', 'I'):
                    pose = self._lookup_pose()
                    if pose is None:
                        continue
                    with self._lock:
                        self._initial = pose
                        self._targets.clear()
                    self.get_logger().info('Initial pose set; targets cleared (i)')
                elif c in ('t', 'T'):
                    pose = self._lookup_pose()
                    if pose is None:
                        continue
                    with self._lock:
                        if self._initial is None:
                            self.get_logger().warn('Set initial with i before t')
                            continue
                        self._targets.append(pose)
                        n = len(self._targets)
                    self.get_logger().info(f'Appended target #{n} (t)')
                elif c in ('r', 'R'):
                    with self._lock:
                        self._initial = None
                        self._targets.clear()
                    self.get_logger().info('Session reset (r)')
                elif c in ('s', 'S'):
                    self._save()
                elif c in ('q', 'Q'):
                    self.get_logger().info('Quit (q)')
                    self._running = False
                    break
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)


def main(args=None):
    rclpy.init(args=args)
    node = EEPoseRecorder()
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
