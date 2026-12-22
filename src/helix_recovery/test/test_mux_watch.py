"""RECOVER must notice when a held stop does not come out of the velocity mux."""
import threading
import time
from types import SimpleNamespace

import pytest
from geometry_msgs.msg import Twist
from helix_recovery.recovery_node import MuxWatch, RecoveryNode, is_zero
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

from helix_msgs.msg import RecoveryHint


def _run(outputs, hold=(1.0, 20.0), until=20.0, timeout=0.5):
    """Check at 20 Hz; ``outputs(t)`` is "zero", "other" or None. Return reports."""
    watch, reports = MuxWatch(timeout), []
    for tick in range(int(until * 20)):
        t = tick / 20
        out = outputs(t)
        if out:
            watch.on_output(out == "zero", t)
        problem = watch.check(hold[0] if hold[0] <= t < hold[1] else None, t)
        if problem:
            reports.append((t, problem))
    return reports


def test_quiet_when_the_stop_is_delivered():
    assert _run(lambda t: "zero" if t >= 1.4 else "other") == []


def test_quiet_when_not_holding():
    assert _run(lambda t: "other", hold=(99.0, 99.0)) == []


def test_silence_is_reported_and_repeated_every_5_seconds():
    reports = _run(lambda t: "zero" if t < 3.0 else None, until=14.0)
    assert [round(t, 1) for t, _ in reports] == [3.5, 8.5, 13.5]
    assert "is silent" in reports[0][1]


def test_an_override_is_reported_as_such():
    reports = _run(lambda t: "other", until=3.0)
    assert len(reports) == 1
    assert "non-zero" in reports[0][1]


def test_recovery_and_a_second_loss_are_reported_again():
    reports = _run(lambda t: None if 3.0 <= t < 4.0 or t >= 5.0 else "zero", until=6.0)
    assert [round(t, 1) for t, _ in reports] == [3.5, 5.5]


def test_is_zero_checks_all_six_axes():
    assert is_zero(Twist())
    for part in ("linear", "angular"):
        for axis in "xyz":
            twist = Twist()
            setattr(getattr(twist, part), axis, 0.1)
            assert not is_zero(twist)


STOP = RecoveryHint(suggested_action="STOP_AND_HOLD", rule_matched="R1")


class Harness:
    """An active RECOVER in its executor; records what it sends."""

    def __init__(self, mux_topic=""):
        self.node = RecoveryNode()
        self.node.set_parameters([
            Parameter("enabled", value=True), Parameter("mux_output_topic", value=mux_topic)])
        self.faults, self.beats = [], []
        self.node._heartbeat._pub = SimpleNamespace(publish=self.beats.append)
        self.node.trigger_configure()
        self.node.trigger_activate()
        self.node._pub_fault.publish = self.faults.append
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

    def spin_until(self, condition, timeout_sec=20.0):
        deadline = time.monotonic() + timeout_sec
        while not condition() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.02)
        return condition()

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        self.spin_until(lambda: time.monotonic() >= end, seconds + 1.0)

    def violations(self):
        return [f.context_values[0] for f in self.faults]


@pytest.fixture
def harness():
    made = []

    def make(**kwargs):
        made.append(Harness(**kwargs))
        return made[-1]

    yield make
    for h in made:
        h.executor.remove_node(h.node)
        h.node.destroy_node()


def test_node_raises_an_error_fault_when_nothing_comes_out(harness):
    h = harness(mux_topic="/cmd_vel")
    h.node._on_hint(STOP)
    assert h.spin_until(lambda: h.faults)
    assert (h.faults[0].fault_type, h.faults[0].severity) == ("NETWORK", 2)
    assert h.violations()[0] == "stop_not_delivered"


def test_off_without_a_mux_output_topic(harness):
    h = harness()
    h.node._on_hint(STOP)
    h.spin_for(1.0)
    assert "stop_not_delivered" not in h.violations()


@pytest.mark.parametrize("failure", ["raises", "blocks"])
def test_failing_stop_publisher_is_a_fault_and_silences_the_heartbeat(harness, failure):
    h = harness(mux_topic="/cmd_vel")
    assert h.spin_until(lambda: len(h.beats) >= 3), "no heartbeat while healthy"
    works, zeros = threading.Event(), []

    def publish(msg):
        if not works.is_set():
            if failure == "raises":
                raise RuntimeError("publisher broken")
            while not works.is_set():
                time.sleep(0.01)
        zeros.append(msg)

    h.node._pub_cmd.publish = publish
    try:
        h.node._on_hint(STOP)
        assert h.spin_until(lambda: {"stop_not_published", "stop_not_delivered"}
                            <= set(h.violations()))
        fault = h.faults[h.violations().index("stop_not_published")]
        assert (fault.fault_type, fault.severity) == ("NETWORK", 2)
        cause = "publisher broken" if failure == "raises" else "stuck in publish"
        assert cause in fault.detail
        beats = len(h.beats)
        h.spin_for(1.0)
        assert len(h.beats) == beats, "a RECOVER that cannot stop the robot looks healthy"
        assert zeros == []
    finally:
        works.set()
    assert h.spin_until(lambda: zeros and len(h.beats) > beats), "did not recover"
