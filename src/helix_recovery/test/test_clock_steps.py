"""Clock steps and a missing /clock must not affect RECOVER's stop or cooldown."""
import time
from types import SimpleNamespace

import pytest
from helix_recovery.recovery_node import RecoveryNode, SafetyEnvelope
from rclpy.parameter import Parameter

from helix_msgs.msg import RecoveryHint
from helix_recovery import recovery_node

STOP = RecoveryHint(suggested_action="STOP_AND_HOLD", rule_matched="R1")

HOUR = 3600.0
WALL_EPOCH = 1_790_000_000.0
# Cooldown is 5 s, so of these stops the ones at 0, 6, 20 and 26 are accepted.
STOPS = [0, 1, 2, 3, 4, 6, 7, 20, 21, 26]


def _run(monkeypatch, steps=()):
    """Send a STOP hint at each time in STOPS; return the times of accepted ones."""
    state = SimpleNamespace(t=0.0)

    def wall():
        offset = 0.0
        for at, value in steps:
            if state.t >= at:
                offset = value
        return WALL_EPOCH + state.t + offset

    node = RecoveryNode()
    node.get_clock = lambda: SimpleNamespace(
        ros_time_is_active=False,
        now=lambda: SimpleNamespace(nanoseconds=int(wall() * 1e9)))
    # raising=False: before the fix the module did not use the time module.
    monkeypatch.setattr(
        recovery_node, "time",
        SimpleNamespace(monotonic=lambda: 100.0 + state.t, time=wall), raising=False)
    node._envelope = SafetyEnvelope(enabled=True, cooldown_seconds=5.0)
    audits = []
    node._pub_audit = SimpleNamespace(publish=audits.append)
    try:
        for t in STOPS:
            state.t = float(t)
            node._on_hint(STOP)
            assert audits[-1].timestamp == pytest.approx(wall(), abs=1e-3)
        return [t for t, a in zip(STOPS, audits) if a.status == "ACCEPTED"]
    finally:
        node._pub_audit = None
        del node.get_clock
        node.destroy_node()


STEPS = {
    "back_between_faults": [(10.0, -HOUR)],
    "back_during_cooldown": [(0.5, -HOUR)],
    "forward_during_cooldown": [(0.5, HOUR)],
    "repeated": [(0.5, -HOUR), (2.5, HOUR), (10.0, -2 * HOUR), (20.5, 0.0)],
}


@pytest.mark.parametrize("steps", STEPS.values(), ids=STEPS.keys())
def test_cooldown_unchanged_by_wall_clock_steps(monkeypatch, steps):
    assert _run(monkeypatch) == [0, 6, 20, 26]
    assert _run(monkeypatch, steps=steps) == [0, 6, 20, 26]


def test_stop_needs_neither_the_clock_topic_nor_the_executor():
    """use_sim_time with no /clock: the node is never spun, yet zeros flow."""
    node = RecoveryNode()
    node.set_parameters([
        Parameter("use_sim_time", value=True), Parameter("enabled", value=True),
        Parameter("cooldown_seconds", value=0.2)])
    warnings, zeros, audits = [], [], []
    logger = node.get_logger()
    node.get_logger = lambda: SimpleNamespace(
        warn=warnings.append, info=logger.info, error=logger.error)
    try:
        node.trigger_configure()
        node.trigger_activate()
        assert node.get_clock().ros_time_is_active
        assert any("use_sim_time" in w for w in warnings)
        node._pub_cmd.publish = zeros.append
        node._pub_audit.publish = audits.append
        node._on_hint(STOP)
        time.sleep(0.5)
        assert 5 <= len(zeros) <= 12
        # Nor may a frozen /clock keep the cooldown closed for later stops.
        node._on_hint(RecoveryHint(suggested_action="RESUME", rule_matched="R2"))
        node._on_hint(STOP)
        assert [a.status for a in audits] == ["ACCEPTED"] * 3
    finally:
        node.destroy_node()
