"""Clock steps and bag replay must not change the STOP cooldown."""
import importlib
from types import SimpleNamespace

import pytest
from helix_recovery.recovery_node import RecoveryNode, SafetyEnvelope

from helix_msgs.msg import RecoveryHint

HOUR = 3600.0
WALL_EPOCH = 1_790_000_000.0
# Cooldown is 5 s, so of these stops the ones at 0, 6, 20 and 26 are accepted.
STOPS = [0, 1, 2, 3, 4, 6, 7, 20, 21, 26]


def _run(monkeypatch, steps=(), sim=None):
    """Send a STOP hint at each time in STOPS; return the audited statuses."""
    state = SimpleNamespace(t=0.0)

    def wall():
        offset = 0.0
        for at, value in steps:
            if state.t >= at:
                offset = value
        return WALL_EPOCH + state.t + offset

    def node_time():
        return sim(state.t) if sim else wall()

    clock = SimpleNamespace(
        ros_time_is_active=sim is not None,
        now=lambda: SimpleNamespace(nanoseconds=int(node_time() * 1e9)))
    try:
        timebase = importlib.import_module("helix_core.timebase")
        monkeypatch.setattr(
            timebase, "time", SimpleNamespace(monotonic=lambda: 100.0 + state.t))
    except ImportError:
        pass

    node = RecoveryNode()
    node.get_clock = lambda: clock
    node._envelope = SafetyEnvelope(enabled=True, cooldown_seconds=5.0)
    audits = []
    node._pub_audit = SimpleNamespace(publish=audits.append)
    try:
        for t in STOPS:
            state.t = float(t)
            node._on_hint(RecoveryHint(suggested_action="STOP_AND_HOLD", rule_matched="R1"))
            assert audits[-1].timestamp == pytest.approx(node_time(), abs=1e-3)
        return [a.status for a in audits]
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


def _accepted(statuses):
    return [t for t, s in zip(STOPS, statuses) if s == "ACCEPTED"]


@pytest.mark.parametrize("steps", STEPS.values(), ids=STEPS.keys())
def test_cooldown_unchanged_by_wall_clock_steps(monkeypatch, steps):
    assert _accepted(_run(monkeypatch)) == [0, 6, 20, 26]
    assert _accepted(_run(monkeypatch, steps=steps)) == [0, 6, 20, 26]


def test_replay_counts_the_cooldown_in_sim_time(monkeypatch):
    assert _accepted(_run(monkeypatch, sim=lambda t: 5000.0 + t)) == [0, 6, 20, 26]


def test_looping_bag_cannot_mute_stops_beyond_the_cooldown(monkeypatch):
    """After the bag jumps back at 10 s, a stop is delayed by 5 s at most."""
    accepted = _accepted(
        _run(monkeypatch, sim=lambda t: 5000.0 + (t if t < 10 else t - 10)))
    assert 26 in accepted
