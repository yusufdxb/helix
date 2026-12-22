"""Clock steps and bag replay must not change when DIAGNOSE releases a stop."""
import importlib
from types import SimpleNamespace

import pytest
from helix_diagnosis.diagnosis_node import DiagnosisNode

from helix_msgs.msg import FaultEvent

HOUR = 3600.0
WALL_EPOCH = 1_790_000_000.0


class Clocks:
    """A node clock and a monotonic clock that a scenario drives separately."""

    def __init__(self, monkeypatch, node, ros=None, rate=1.0, steps=()):
        self.t = 0.0          # scenario seconds, in the timeline of the node clock
        self._ros = ros       # callable t -> sim time when use_sim_time is active
        self._rate = rate     # sim seconds per monotonic second
        self._steps = steps
        node.get_clock = lambda: self
        try:
            timebase = importlib.import_module("helix_core.timebase")
        except ImportError:
            return
        monkeypatch.setattr(
            timebase, "time",
            SimpleNamespace(monotonic=lambda: 100.0 + self.t / self._rate))

    @property
    def ros_time_is_active(self):
        return self._ros is not None

    def now(self):
        if self._ros is not None:
            seconds = self._ros(self.t)
        else:
            offset = 0.0
            for at, value in self._steps:
                if self.t >= at:
                    offset = value
            seconds = WALL_EPOCH + self.t + offset
        return SimpleNamespace(nanoseconds=int(seconds * 1e9))


def _run(monkeypatch, fault_times, **clock_kwargs):
    """Tick at 10 Hz for 30 s with faults at the given times; return the hints."""
    node = DiagnosisNode()
    clocks = Clocks(monkeypatch, node, **clock_kwargs)
    hints = []
    node._publish = lambda hint: hints.append((clocks.t, hint.suggested_action))
    fault = FaultEvent(
        node_name="rate_hz/utlidar_cloud", fault_type="ANOMALY", severity=2,
        context_keys=["metric_name"], context_values=["rate_hz/utlidar_cloud"])
    try:
        for tick in range(300):
            clocks.t = tick / 10
            if clocks.t in fault_times:
                node._on_fault(fault)
            node._on_tick()
        return hints
    finally:
        del node.get_clock
        node.destroy_node()


# Fault once a second over 5-10 s and 20-25 s; each should release 3 s later.
FAULTS = {float(t) for t in [*range(5, 11), *range(20, 26)]}
STEPS = {
    "back_while_holding": [(11.0, -HOUR)],
    "back_during_active_fault": [(25.05, -HOUR)],
    "forward_during_active_fault": [(7.5, HOUR)],
    "forward_during_clear_window": [(11.0, HOUR)],
    "repeated": [(7.5, HOUR), (11.0, -HOUR), (22.5, 2 * HOUR), (26.0, 0.0)],
}


@pytest.mark.parametrize("steps", STEPS.values(), ids=STEPS.keys())
def test_stop_and_resume_unchanged_by_wall_clock_steps(monkeypatch, steps):
    control = _run(monkeypatch, FAULTS)
    assert [a for _, a in control] == [
        *["STOP_AND_HOLD"] * 6, "RESUME", *["STOP_AND_HOLD"] * 6, "RESUME"]
    assert _run(monkeypatch, FAULTS, steps=steps) == control


@pytest.mark.parametrize("rate", [0.25, 1.0, 10.0])
def test_clear_window_is_counted_in_sim_time_during_replay(monkeypatch, rate):
    """use_sim_time: a bag played at any rate gives the hints it gave live."""
    replay = _run(monkeypatch, FAULTS, ros=lambda t: 5000.0 + t, rate=rate)
    assert replay == _run(monkeypatch, FAULTS)


def test_looping_bag_still_releases_the_hold(monkeypatch):
    """`ros2 bag play --loop` jumps back mid-hold; the hold must still end."""
    hints = _run(monkeypatch, {5.0}, ros=lambda t: 5000.0 + (t if t < 6.0 else t - 6.0))
    assert [a for _, a in hints] == ["STOP_AND_HOLD", "RESUME"]
    assert hints[1][0] == pytest.approx(8.0, abs=0.25)


def test_looping_bag_does_not_release_a_live_fault(monkeypatch):
    faults = {float(t) for t in range(5, 30)}
    hints = _run(monkeypatch, faults, ros=lambda t: 5000.0 + t % 7.0)
    assert {a for _, a in hints} == {"STOP_AND_HOLD"}


def test_first_clock_message_is_not_elapsed_time(monkeypatch):
    """Sim time reads 0 until /clock arrives, then jumps to the bag's epoch."""
    hints = _run(monkeypatch, {5.0}, ros=lambda t: 0.0 if t < 6.0 else WALL_EPOCH + t)
    assert hints[1][1] == "RESUME"
    assert hints[1][0] >= 8.0
