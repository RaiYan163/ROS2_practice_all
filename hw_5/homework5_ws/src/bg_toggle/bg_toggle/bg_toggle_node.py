#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Joy
from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType
from rcl_interfaces.srv import SetParameters
from std_srvs.srv import Empty



class BgToggleNode(Node):
    def __init__(self):
        super().__init__('bg_toggle_node')
        
        self.declare_parameter('button_index', 0)
        self.button_index = int(self.get_parameter('button_index').value)

        self.declare_parameter('color_a_r', 100)
        self.declare_parameter('color_a_g', 150)
        self.declare_parameter('color_a_b', 255)

        self.declare_parameter('color_b_r', 150)
        self.declare_parameter('color_b_g', 80)
        self.declare_parameter('color_b_b', 200)

        self.color_a = (
            int(self.get_parameter('color_a_r').value),
            int(self.get_parameter('color_a_g').value),
            int(self.get_parameter('color_a_b').value),
        )

        self.color_b = (
            int(self.get_parameter('color_b_r').value),
            int(self.get_parameter('color_b_g').value),
            int(self.get_parameter('color_b_b').value),
        )

        self.use_color_a = True

        self.prev_pressed = False

        self.joy_sub = self.create_subscription(
            Joy,
            '/joy',
            self.joy_callback,
            10
        )

        # Track last time we received /joy (for disconnect detection)
        self.last_joy_time = self.get_clock().now()
        self.joy_timeout_sec = 2.0
        self.joy_missing_warned = False

        # Check periodically whether joystick messages are missing
        self.timer = self.create_timer(1.0, self.check_joy_timeout)

        # --- Service clients to turtlesim ---
        self.set_params_client = self.create_client(SetParameters, '/turtlesim/set_parameters')
        self.clear_client = self.create_client(Empty, '/turtlesim/clear')

        # Readiness check
        if not self.set_params_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("Service /turtlesim/set_parameters not available yet. Is turtlesim running?")
        if not self.clear_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("Service /turtlesim/clear not available yet. Is turtlesim running?")

        self.get_logger().info(f"bg_toggle_node started. Listening to /joy (button_index={self.button_index}) on joystick")

    def joy_callback(self, msg: Joy):
        # We received a /joy message, so update last seen time
        self.last_joy_time = self.get_clock().now()

        # If joystick was previously missing, mark it as back
        if self.joy_missing_warned:
            self.get_logger().info("Joystick messages resumed.")
            self.joy_missing_warned = False

        if self.button_index < 0 or self.button_index >= len(msg.buttons):
            self.get_logger().warn(
                f"button_index {self.button_index} is out of range. /joy has {len(msg.buttons)} buttons."

            )
            return
        
        pressed_now = (msg.buttons[self.button_index] == 1)

        if pressed_now and not self.prev_pressed:
            selected = self.color_a if self.use_color_a else self.color_b
            name = "A" if self.use_color_a else "B"

            self.get_logger().info(f"Button press -> Color {name} selected: {selected}")

            # Apply the background color to turtlesim
            r, g, b = selected
            self.apply_background_color(r, g, b)

            # flip for next press
            self.use_color_a = not self.use_color_a

        
        
        self.prev_pressed = pressed_now

    def check_joy_timeout(self):
        now = self.get_clock().now()
        dt = (now - self.last_joy_time).nanoseconds / 1e9

        if dt > self.joy_timeout_sec and not self.joy_missing_warned:
            self.get_logger().warn(
                f"No /joy messages for {dt:.1f}s. Joystick may be disconnected or joy_node stopped."
            )
            self.joy_missing_warned = True

    def apply_background_color(self, r: int, g: int, b: int):
        # Build SetParameters request
        req = SetParameters.Request()

        def make_int_param(name: str, value: int) -> Parameter:
            p = Parameter()
            p.name = name
            pv = ParameterValue()
            pv.type = ParameterType.PARAMETER_INTEGER
            pv.integer_value = int(value)
            p.value = pv
            return p

        req.parameters = [
            make_int_param('background_r', r),
            make_int_param('background_g', g),
            make_int_param('background_b', b),
        ]

        # Call set_parameters
        future = self.set_params_client.call_async(req)
        future.add_done_callback(self._on_set_params_done)

    def _on_set_params_done(self, future):
        try:
            resp = future.result()
        except Exception as e:
            self.get_logger().error(f"Failed to call set_parameters: {e}")
            return

        # If any parameter set failed, print reason and stop
        all_ok = all(r.successful for r in resp.results)
        if not all_ok:
            for i, r in enumerate(resp.results):
                if not r.successful:
                    self.get_logger().error(f"Set parameter failed at index {i}: {r.reason}")
            return

        # Now call /clear to apply
        clear_future = self.clear_client.call_async(Empty.Request())
        clear_future.add_done_callback(self._on_clear_done)

    def _on_clear_done(self, future):
        try:
            future.result()
            self.get_logger().info("Called /turtlesim/clear (background should update).")
        except Exception as e:
            self.get_logger().error(f"Failed to call /clear: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = BgToggleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
