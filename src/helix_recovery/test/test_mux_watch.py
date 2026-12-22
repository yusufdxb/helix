"""RECOVER must notice when a held stop does not come out of the velocity mux."""
import time

from geometry_msgs.msg import Twist
from helix_recovery.recovery_node import MuxWatch, RecoveryNode, is_zero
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


def _hold(topic):
    node = RecoveryNode()
    node.set_parameters([
        Parameter("enabled", value=True), Parameter("mux_output_topic", value=topic)])
    faults = []
    try:
        node.trigger_configure()
        node.trigger_activate()
        node._pub_fault.publish = faults.append
        node._on_hint(RecoveryHint(suggested_action="STOP_AND_HOLD", rule_matched="R1"))
        time.sleep(1.0)
        return faults
    finally:
        node.destroy_node()


def test_node_raises_an_error_fault_when_nothing_comes_out():
    faults = _hold("/cmd_vel")
    assert len(faults) == 1
    assert (faults[0].fault_type, faults[0].severity) == ("NETWORK", 2)
    assert "stop_not_delivered" in faults[0].context_values


def test_off_without_a_mux_output_topic():
    assert _hold("") == []
