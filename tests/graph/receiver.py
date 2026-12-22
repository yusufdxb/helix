"""Logs the monotonic time and value of every message on /helix/stop to the file given as argument 1."""

import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool

rclpy.init(args=sys.argv)
node = rclpy.create_node("receiver")
out = open(sys.argv[1], "w", buffering=1)
qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
node.create_subscription(Bool, "/helix/stop", lambda m: out.write(f"{time.monotonic():.6f} {int(m.data)}\n"), qos)
try:
    rclpy.spin(node)
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
