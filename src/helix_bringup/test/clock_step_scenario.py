"""Processes for test_clock_step_timers.py, one role per process.

    clock_step_scenario.py node <name>      spin one HELIX node, as its main() does
    clock_step_scenario.py observe <start> <end> <publisher> <time>
        record when messages arrive (monotonic time) and print them as JSON;
        publisher "fault" sends one LiDAR fault at <time>, "teleop" sends
        joystick commands until <time>

The nodes run under clock_step_shim.so, the observer does not. Each node has
its own process because a node that shares an executor is woken by the others'
messages, which hides a stalled wait.
"""
import json
import sys
import time
from collections import defaultdict

import rclpy
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray, String

from helix_msgs.msg import FaultEvent, RecoveryHint

STOP = RecoveryHint(suggested_action="STOP_AND_HOLD", rule_matched="R1")


def _node_class(name):
    from helix_adapter.json_state_parser import JsonStateParser
    from helix_adapter.pose_drift_monitor import PoseDriftMonitor
    from helix_adapter.topic_rate_monitor import TopicRateMonitor
    from helix_diagnosis.context_buffer import ContextBuffer
    from helix_diagnosis.diagnosis_node import DiagnosisNode
    from helix_recovery.recovery_node import RecoveryNode
    return {c.__name__: c for c in (
        JsonStateParser, PoseDriftMonitor, TopicRateMonitor, ContextBuffer,
        DiagnosisNode, RecoveryNode)}[name]


def run_node(name, *ros_args):
    rclpy.init(args=["--ros-args", *ros_args])
    node = _node_class(name)()
    if name == "RecoveryNode":
        node.set_parameters([Parameter("enabled", value=True)])
    node.trigger_configure()
    node.trigger_activate()
    if name == "RecoveryNode":
        node._on_hint(STOP)  # hold from the start; no message wakes the node later
    rclpy.spin(node)


def observe(start, end, publisher, when):
    rclpy.init()
    node = rclpy.create_node("clock_step_observer")
    seen = defaultdict(list)

    def record(key):
        now = time.monotonic()
        if start <= now <= end:
            seen[key].append(now)

    node.create_subscription(String, "/helix/heartbeat", lambda m: record(f"beat {m.data}"), 100)
    node.create_subscription(
        Float64MultiArray, "/helix/metrics",
        lambda m: record(f"metric {m.layout.dim[0].label}"), 100)
    node.create_subscription(Twist, "/helix/cmd_vel", lambda _: record("zero"), 100)
    node.create_subscription(
        Twist, "/cmd_vel", lambda m: record("mux zero" if m.linear.x == 0.0 else "mux other"), 100)
    node.create_subscription(
        RecoveryHint, "/helix/recovery_hints", lambda m: record(m.suggested_action), 10)
    node.create_subscription(
        FaultEvent, "/helix/faults", lambda m: record(f"fault {m.node_name}"), 10)
    faults = node.create_publisher(FaultEvent, "/helix/faults", 10)
    teleop = node.create_publisher(Twist, "/teleop/cmd_vel", 10)
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
        now = time.monotonic()
        if publisher == "teleop" and now < when:
            command = Twist()
            command.linear.x = 0.4
            teleop.publish(command)
        if publisher == "fault" and now >= when:
            faults.publish(FaultEvent(
                node_name="injected", fault_type="ANOMALY", severity=2,
                context_keys=["metric_name"], context_values=["rate_hz/utlidar_cloud"]))
            publisher = None
    print(json.dumps(seen))


if __name__ == "__main__":
    if sys.argv[1] == "node":
        run_node(*sys.argv[2:])
    else:
        observe(float(sys.argv[2]), float(sys.argv[3]), sys.argv[4], float(sys.argv[5]))
