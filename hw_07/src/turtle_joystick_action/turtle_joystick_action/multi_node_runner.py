import rclpy
from rclpy.executors import MultiThreadedExecutor
from turtle_joystick_action.joystick_controller import JoystickController
from turtle_joystick_action.mad_turtle_control import MadTurtleControl


def main(args=None):
    rclpy.init(args=args)

    joystick_node = JoystickController()
    mad_turtle_node = MadTurtleControl()

    executor = MultiThreadedExecutor()
    executor.add_node(joystick_node)
    executor.add_node(mad_turtle_node)

    try:
        executor.spin()
    finally:
        executor.shutdown()
        joystick_node.destroy_node()
        mad_turtle_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()