"""Publishes a constant Twist, standing in for a controller. Argument 1 only tags the process."""

import sys

import rclpy
from geometry_msgs.msg import Twist

rclpy.init(args=sys.argv)
node = rclpy.create_node("twist_source")
pub = node.create_publisher(Twist, "out", 10)
msg = Twist()
msg.linear.x = float(node.declare_parameter("vx", 0.2).value)
node.create_timer(0.05, lambda: pub.publish(msg))
try:
    rclpy.spin(node)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
