"""Run every HELIX node with a timer in one process and step its wall clock.

Started by test_clock_step_timers.py under LD_PRELOAD=clock_step_shim.so.
Prints one JSON object: phase -> timer -> number of times it fired, plus the
zero-velocity commands RECOVER published while holding a stop.
"""
import ctypes
import json
import os
import sys
import time
from collections import Counter

import rclpy
from geometry_msgs.msg import Twist
from helix_adapter.json_state_parser import JsonStateParser
from helix_adapter.pose_drift_monitor import PoseDriftMonitor
from helix_adapter.topic_rate_monitor import TopicRateMonitor
from helix_core.heartbeat_monitor import HeartbeatMonitor
from helix_core.liveliness_beacon import LivelinessBeacon
from helix_diagnosis.diagnosis_node import DiagnosisNode
from helix_recovery.recovery_node import RecoveryNode
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from helix_msgs.msg import RecoveryHint

PHASE_SEC = 2.5
HOUR = 3600

fired = Counter()
_create_timer = Node.create_timer


def _counting_create_timer(self, period, callback, *args, **kwargs):
    key = f"{self.get_name()}:{callback.__name__}"

    def counted():
        fired[key] += 1
        callback()

    return _create_timer(self, period, counted, *args, **kwargs)


def main() -> None:
    step_wall_clock = ctypes.CDLL(None).clock_step_set
    Node.create_timer = _counting_create_timer
    rclpy.init()
    nodes = [cls() for cls in (
        TopicRateMonitor, PoseDriftMonitor, JsonStateParser,
        HeartbeatMonitor, DiagnosisNode, RecoveryNode)]
    recovery = nodes[-1]
    recovery.set_parameters([Parameter("enabled", value=True)])
    executor = SingleThreadedExecutor()
    for node in nodes:
        node.trigger_configure()
        node.trigger_activate()
        executor.add_node(node)
    beacon = LivelinessBeacon(recovery)
    beacon.start()

    observer = rclpy.create_node("clock_step_observer")
    observer.create_subscription(
        Twist, "/helix/cmd_vel", lambda _msg: fired.update(["zero_twist"]), 10)
    executor.add_node(observer)
    recovery._on_hint(RecoveryHint(suggested_action="STOP_AND_HOLD", rule_matched="R1"))

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.02)

    spin(1.0)  # discovery
    result = {}
    for phase, offset in (
            ("steady", 0), ("back", -HOUR), ("forward", HOUR), ("back_again", -2 * HOUR)):
        wall, mono = time.time(), time.monotonic()
        previous = result.get("offset", 0)
        step_wall_clock(offset)
        moved = (time.time() - wall) - (time.monotonic() - mono)
        assert abs(moved - (offset - previous)) < 0.5, "wall clock did not step"
        result["offset"] = offset
        fired.clear()
        spin(PHASE_SEC)
        result[phase] = dict(fired)
    print(json.dumps(result))
    sys.stdout.flush()
    os._exit(0)  # skip DDS teardown under a stepped clock


if __name__ == "__main__":
    main()
