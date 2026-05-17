#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from calculator_interfaces.srv import Calculate
from std_msgs.msg import String
import time
from datetime import datetime


class CalculatorServerNode(Node): 
    def __init__(self):
        super().__init__("calculator_demo")
        
        # Store username (default: Unknown)
        self.username = "Unknown"
        
        # Create subscriber for username
        self.subscriber_ = self.create_subscription(
            String,
            "/username",
            self.callback_username,
            10
        )
        
        # Declare decimal parameter (default: 3 decimal places)
        self.declare_parameter('decimal', 3)
        
        self.server_ = self.create_service(Calculate, "calculate", self.callback_calculate)

        self.get_logger().info("Calculator Server has been started")

    def callback_username(self, msg):
        """Callback to receive and store username"""
        self.username = msg.data
        self.get_logger().info(f"Received username: {self.username}")

    def callback_calculate(self, request: Calculate.Request, response: Calculate.Response):
        # Perform calculation based on operation
        if request.operation == "+":
            response.result = request.a + request.b
        elif request.operation == "-":
            response.result = request.a - request.b
        elif request.operation == "*":
            response.result = request.a * request.b
        elif request.operation == "/":
            if request.b != 0:
                response.result = request.a / request.b
            else:
                self.get_logger().error("Division by zero!")
                response.result = 0.0
        else:
            self.get_logger().error(f"Unknown operation: {request.operation}")
            response.result = 0.0
        
        # Capture server timestamp
        response.server_time = int(time.time())
        
        # Get decimal parameter value
        decimal_places = self.get_parameter('decimal').value
        
        # Format result with specified decimal places
        formatted_result = f"{response.result:.{decimal_places}f}"
        
        # Convert timestamps to readable time format (HH:MM:SS)
        server_time_readable = datetime.fromtimestamp(response.server_time).strftime("%H:%M:%S")
        client_time_readable = datetime.fromtimestamp(request.client_time).strftime("%H:%M:%S")
        
        # Build the output message
        output_msg = (
            f"[{self.username}] [Current Time: {server_time_readable}] [Displayed Decimal: {decimal_places}]: "
            f"Received a Input {request.a} {request.operation} {request.b} that sent at {client_time_readable}. "
            f"The calculation result is: {formatted_result}"
        )
        
        # Print the formatted output
        self.get_logger().info(output_msg)
        
        return response
    



def main(args=None):
    rclpy.init(args=args)
    node = CalculatorServerNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
