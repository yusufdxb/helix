"""RECOVER after its process was frozen: any stop wins, a RESUME waits."""
from types import SimpleNamespace

import pytest
from helix_core.timebase import SETTLE_SEC
from helix_recovery.recovery_node import RecoveryNode, SafetyEnvelope

from helix_msgs.msg import RecoveryHint
from helix_recovery import recovery_node

STOP = RecoveryHint(suggested_action="STOP_AND_HOLD", rule_matched="R1")
RESUME = RecoveryHint(suggested_action="RESUME", rule_matched="R2")


@pytest.fixture
def recover(monkeypatch):
    clock = SimpleNamespace(now=100.0)
    monkeypatch.setattr(recovery_node, "time", SimpleNamespace(
        monotonic=lambda: clock.now, time=lambda: clock.now))
    node = RecoveryNode()
    node._envelope = SafetyEnvelope(enabled=True, cooldown_seconds=5.0)
    audits = []
    node._pub_audit = SimpleNamespace(publish=audits.append)
    node._pub_fault = SimpleNamespace(publish=lambda _: None)
    node._heartbeat = SimpleNamespace(start=lambda: None, stop=lambda: None)
    recover = SimpleNamespace(
        hint=node._on_hint, statuses=lambda: [a.status for a in audits],
        holding=lambda: node._current_action == "STOP_AND_HOLD")

    def advance(seconds):
        clock.now += seconds
        node._stop_thread_ok_at = clock.now
        node._on_watch_tick()

    def freeze(seconds):
        clock.now += seconds
        node.on_resumed(seconds)

    recover.advance, recover.freeze = advance, freeze
    yield recover
    node._pub_audit = node._pub_fault = None
    node.destroy_node()


def test_any_queued_stop_is_accepted(recover):
    recover.freeze(7.0)
    for hint in (STOP, RESUME, STOP):
        recover.hint(hint)
    assert recover.statuses() == ["ACCEPTED", "DEFERRED_AFTER_PAUSE", "ACCEPTED"]
    recover.advance(SETTLE_SEC + 1.0)
    assert recover.holding()


def test_a_stop_shortly_before_the_freeze_does_not_block_one_after_it(recover):
    recover.hint(STOP)
    recover.hint(RESUME)
    recover.freeze(1.0)
    recover.hint(STOP)
    assert recover.holding()


def test_a_resume_waits_and_then_releases(recover):
    recover.hint(STOP)
    recover.freeze(7.0)
    recover.hint(RESUME)
    recover.advance(SETTLE_SEC - 0.1)
    assert recover.holding()
    recover.advance(0.2)
    assert not recover.holding()


def test_a_stop_cancels_a_waiting_resume(recover):
    recover.hint(STOP)
    recover.freeze(7.0)
    recover.hint(RESUME)
    recover.advance(1.0)
    recover.hint(STOP)
    recover.advance(2 * SETTLE_SEC)
    assert recover.holding()


def test_another_pause_makes_a_resume_wait_longer(recover):
    recover.hint(STOP)
    recover.freeze(7.0)
    recover.hint(RESUME)
    recover.advance(3.0)
    recover.freeze(0.3)
    recover.advance(SETTLE_SEC - 0.1)
    assert recover.holding()
    recover.advance(0.2)
    assert not recover.holding()


def test_without_a_pause_nothing_changes(recover):
    for hint in (STOP, RESUME, STOP):
        recover.hint(hint)
    assert recover.statuses() == ["ACCEPTED", "ACCEPTED", "SUPPRESSED_COOLDOWN"]
