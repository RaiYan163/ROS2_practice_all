#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from calculator_interfaces.srv import Calculate
from std_msgs.msg import String
import time
from functools import partial



class CalculatorClientNode(Node): 
    def __init__(self):
        super().__init__("calculator_client")
        
        # Create publisher for username
        self.publisher_ = self.create_publisher(String, "/username", 10)
        
        self.client_ = self.create_client(Calculate, "calculate")

    def publish_username(self, username: str):
        """Publish username to /username topic"""
        msg = String()
        msg.data = username
        self.publisher_.publish(msg)
        self.get_logger().info(f"Published username: {username}")

    def call_calculator(self, a: float, b: float, operation: str):
        while not self.client_.wait_for_service(1.0):
            self.get_logger().warn("Waiting for the server to be ready...")

        request = Calculate.Request()
        request.a = a
        request.b = b
        request.operation = operation
        request.client_time = int(time.time())

        future = self.client_.call_async(request)
        future.add_done_callback(partial(self.callback_calculator, request=request))

    def callback_calculator(self, future, request):
        try:
            response = future.result()
            self.get_logger().info(f"Service returned result: {response.result}, server_time: {response.server_time}")
        except Exception as e:
            self.get_logger().error(f"Service call failed: {e}")



def main(args=None):
    rclpy.init(args=args)
    node = CalculatorClientNode()
    
    # Get arguments from command line: username, a, b, operation
    if len(sys.argv) >= 5:
        username = sys.argv[1]
        a = float(sys.argv[2])
        b = float(sys.argv[3])
        operation = sys.argv[4]
    else:
        node.get_logger().error('Usage: ros2 run calculator calculator_client <username> <a> <b> <operation>')
        node.get_logger().error('Example: ros2 run calculator calculator_client "Shawn" 2 3 "/"')
        return
    
    # Publish username
    node.publish_username(username)
    
    # Call calculator service
    node.call_calculator(a, b, operation)
    
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
