"""Processes for test_clock_step_timers.py, one role per process.

    clock_step_scenario.py node <name>      spin one HELIX node, as its main() does
    clock_step_scenario.py observe <JSON>   see observe()

All run under clock_step_shim.so, as on one computer with one clock. Each node has
its own process because a node that shares an executor is woken by the others'
messages, which hides a stalled wait.
"""
import json
import os
import struct
import sys
import threading
import time
from collections import defaultdict

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.parameter import Parameter
from std_msgs.msg import Float64MultiArray, String

from helix_msgs.msg import FaultEvent, RecoveryHint

READY_TIMEOUT_SEC = 30.0
STALL_SEC = 0.25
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


def trace_publishes(node, path):
    """Log each zero as RECOVER publishes it: time before and after the call,
    and how long the thread has waited for a CPU so far (Linux schedstat)."""
    out, publish = open(path, "w", buffering=1), node._pub_cmd.publish

    def traced(msg):
        before = time.monotonic()
        publish(msg)
        after = time.monotonic()
        with open("/proc/thread-self/schedstat") as f:
            waited = int(f.read().split()[1]) / 1e9
        out.write(f"{before} {after} {waited}\n")

    node._pub_cmd.publish = traced


class PlainTimer:
    """An rclpy timer on the steady clock: HELIX's timers before they had threads."""

    def __init__(self, node, period, callback):
        self._node = node
        self._timer = node.create_timer(
            period, callback, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def cancel(self):
        self._node.destroy_timer(self._timer)

    stop = cancel


def use_plain_timers():
    """Undo the threads, to show what a clock step does without them."""
    from helix_core import heartbeat, timebase
    from helix_recovery import recovery_node
    for module in (timebase, heartbeat, recovery_node):
        module.SteadyTimer = PlainTimer
    recovery_node.SteadyThread = (
        lambda period, tick, on_error: PlainTimer(tick.__self__, period, tick))


def run_node(name, *ros_args):
    if os.environ.get("CLOCK_STEP_PLAIN_TIMERS"):
        use_plain_timers()
    rclpy.init(args=["--ros-args", *ros_args])
    node = _node_class(name)()
    if name == "RecoveryNode":
        node.set_parameters([Parameter("enabled", value=True)])
    node.trigger_configure()
    node.trigger_activate()
    if name == "RecoveryNode":
        trace_publishes(node, os.environ["CLOCK_STEP_TRACE"])
        node._on_hint(STOP)  # hold from the start; no message wakes the node later
    # Spin as the node's own main() does.
    spin = getattr(sys.modules[type(node).__module__], "spin", None)
    if spin is not None:
        spin(node, 5.0)
    else:
        rclpy.spin(node)


def write_schedule(path, steps):
    """Set the shim's schedule; the count goes last because it activates it."""
    with open(path, "r+b", buffering=0) as f:
        f.seek(8)
        f.write(struct.pack(f"={2 * len(steps)}q", *(
            int(v * 1e9) for step in steps for v in step)))
        f.seek(0)
        f.write(struct.pack("=q", len(steps)))


def cpu_wait():
    """Seconds all threads of this process have waited for a CPU so far."""
    total = 0
    for tid in os.listdir("/proc/self/task"):
        try:
            with open(f"/proc/self/task/{tid}/schedstat") as f:
                total += int(f.read().split()[1])
        except OSError:
            pass  # the thread ended
    return total / 1e9


def watch_own_stalls(stalls, waits, wake):
    """Record when this process was not scheduled. sleep() and monotonic() ignore the steps."""
    last = time.monotonic()
    while True:
        time.sleep(0.02)
        now = time.monotonic()
        if now - last > STALL_SEC:
            stalls.append(now)
        last = now
        waits.append((now, cpu_wait()))
        wake()  # a step back can freeze the observer's own wait


def observe(schedule, steps, duration, ready, fault_at=None, teleop_until=None):
    """Wait until every output in ``ready`` was seen, then run the scenario.

    Times are in seconds from its start. Prints when each output arrived, and
    under "observer stall" when the host held up the observer itself.
    ``steps``: (time, wall offset) for the clocks of the processes under test.
    ``fault_at``: send one LiDAR fault. ``teleop_until``: send joystick
    commands from before the start until then.
    """
    rclpy.init()
    node = rclpy.create_node("clock_step_observer")
    seen = defaultdict(list)

    def record(key):
        seen[key].append(time.monotonic())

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
    joystick = Twist()
    joystick.linear.x = 0.4

    def spin_until(end, done=lambda: False):
        next_command = 0.0
        while time.monotonic() < end and not done():
            now = time.monotonic()
            if teleop_until is not None and now >= next_command and (
                    start is None or now < start + teleop_until):
                teleop.publish(joystick)
                next_command = now + 0.05
            rclpy.spin_once(node, timeout_sec=0.02)

    start = None
    # The observer's own subscription is the other match on the fault topic.
    matches = 1 if fault_at is None else 2
    spin_until(time.monotonic() + READY_TIMEOUT_SEC, lambda: (
        set(ready) <= set(seen) and faults.get_subscription_count() >= matches))
    missing = set(ready) - set(seen)
    if missing:
        sys.exit(f"never seen: {sorted(missing)}")
    # A node that is busy at the moment of a step does not stall. The metrics
    # come every 0.5 s and the steps at whole seconds, so start between two.
    seen.clear()
    metrics = [k for k in ready if k.startswith("metric")]
    spin_until(time.monotonic() + 2.0, lambda: metrics and metrics[0] in seen)
    spin_until(time.monotonic() + 0.23)
    seen.clear()
    waits, wake = [], node.create_guard_condition(lambda: None).trigger
    threading.Thread(
        target=watch_own_stalls, args=(seen["observer stall"], waits, wake), daemon=True).start()
    start = time.monotonic()
    write_schedule(schedule, [(start + at, offset) for at, offset in steps])
    if fault_at is not None:
        spin_until(start + fault_at)
        faults.publish(FaultEvent(
            node_name="injected", fault_type="ANOMALY", severity=2,
            context_keys=["metric_name"], context_values=["rate_hz/utlidar_cloud"]))
    spin_until(start + duration)
    print(json.dumps({"start": start, "observer cpu wait": [
        (t - start, w) for t, w in waits], **{k: [t - start for t in v] for k, v in seen.items()}}))


if __name__ == "__main__":
    if sys.argv[1] == "node":
        run_node(*sys.argv[2:])
    else:
        observe(**json.loads(sys.argv[2]))
