"""Wall-clock steps must not change what the sensing nodes report.

Every scenario runs twice, once with a steady wall clock (the control) and
once with steps. The two must emit the same faults at the same moments; only
FaultEvent.timestamp, which is wall time on purpose, may differ.
"""
import math

import pytest
from clock_steps import HOUR, Recorder, SteppedTime
from diagnostic_msgs.msg import DiagnosticStatus
from rcl_interfaces.msg import Log

from helix_core import anomaly_detector, heartbeat_monitor, log_parser

SAMPLE_DT = 0.25

# ── AnomalyDetector ──────────────────────────────────────────────────────────
# Healthy 0-20 s, fault 20-30 s, healthy 30-40 s, fault 40-50 s. With the
# 2 s duration gate and 1 s cooldown each fault emits at +2 s, +3 s, ...
DETECTOR_STEPS = {
    "back_between_faults": [(35.0, -HOUR)],
    "back_during_active_fault": [(41.0, -HOUR)],
    "back_during_cooldown": [(22.5, -HOUR)],
    "forward_during_cooldown": [(22.5, HOUR)],
    "small_back_during_cooldown": [(22.5, -2.0)],
    "repeated": [(22.5, -HOUR), (24.5, HOUR), (35.0, -2 * HOUR), (43.5, 0.0)],
}


def _stale(_n):
    return math.nan


def _runaway(n):
    # Grows tenfold per sample: a constant fault value would enter the window
    # and stop looking anomalous before the 2 s duration gate opens.
    return 1000.0 * 10.0 ** n


def _run_detector(monkeypatch, steps, fault_value):
    clock = SteppedTime(steps)
    monkeypatch.setattr(anomaly_detector, "time", clock)
    node = anomaly_detector.AnomalyDetector()
    try:
        node.trigger_configure()
        faults = Recorder(clock)
        node._fault_pub = faults
        node._window_size = 20
        i = fault_samples = 0
        while clock.t < 50.0:
            in_fault = 20.0 <= clock.t < 30.0 or clock.t >= 40.0
            fault_samples = fault_samples + 1 if in_fault else 0
            node._process_sample(
                "rate", fault_value(fault_samples) if in_fault else 10.0 + (i % 3) * 0.1)
            i += 1
            clock.advance(SAMPLE_DT)
        for t, msg in faults.sent:
            assert msg.timestamp == pytest.approx(
                clock.wall_at(t), abs=1e-3
            ), "FaultEvent.timestamp must stay wall time"
        return faults.times
    finally:
        node._fault_pub = None
        node.destroy_node()


@pytest.mark.parametrize("fault_value", [_stale, _runaway], ids=["stale", "zscore"])
@pytest.mark.parametrize("steps", DETECTOR_STEPS.values(), ids=DETECTOR_STEPS.keys())
def test_detector_emits_the_same_faults(monkeypatch, steps, fault_value):
    control = _run_detector(monkeypatch, [], fault_value)
    assert control == [float(t) for t in [*range(22, 30), *range(42, 50)]]
    assert _run_detector(monkeypatch, steps, fault_value) == control


# ── LogParser ────────────────────────────────────────────────────────────────
# A critical log once a second, 0-12 s and again 20-32 s, dedup window 5 s.
LOG_STEPS = {
    "back_between_faults": [(16.0, -HOUR)],
    "back_during_dedup_window": [(1.5, -HOUR)],
    "forward_during_dedup_window": [(1.5, HOUR)],
    "repeated": [(1.5, -HOUR), (3.5, HOUR), (16.0, -2 * HOUR), (22.5, 0.0)],
}


def _run_log_parser(monkeypatch, tmp_path, steps, start=100.0):
    rules = tmp_path / "rules.yaml"
    rules.write_text(
        "rules:\n"
        "  - {id: r, pattern: boom, fault_type: LOG_PATTERN, severity: 3,"
        " detail_template: d}\n"
    )
    clock = SteppedTime(steps, start=start)
    monkeypatch.setattr(log_parser, "time", clock)
    node = log_parser.LogParser()
    try:
        node._dedup_window = 5.0
        node._rules = node._load_rules(str(rules))
        faults = Recorder(clock)
        node._fault_pub = faults
        while clock.t < 32.0:
            if clock.t < 12.0 or clock.t >= 20.0:
                node._on_log(Log(level=50, name="n", msg="boom"))
            clock.advance(1.0)
        for t, msg in faults.sent:
            assert msg.timestamp == pytest.approx(clock.wall_at(t), abs=1e-3)
        return faults.times
    finally:
        node._fault_pub = None
        node.destroy_node()


@pytest.mark.parametrize("steps", LOG_STEPS.values(), ids=LOG_STEPS.keys())
def test_log_dedup_emits_the_same_faults(monkeypatch, tmp_path, steps):
    control = _run_log_parser(monkeypatch, tmp_path, [])
    assert control == [0.0, 5.0, 10.0, 20.0, 25.0, 30.0]
    assert _run_log_parser(monkeypatch, tmp_path, steps) == control


def test_first_critical_log_right_after_boot_is_not_a_duplicate(monkeypatch, tmp_path):
    """CLOCK_MONOTONIC starts near zero at boot, so "never emitted" cannot be 0.0."""
    assert _run_log_parser(monkeypatch, tmp_path, [], start=1.0)[0] == 0.0


# ── HeartbeatMonitor ─────────────────────────────────────────────────────────
# Beats at 10 Hz, silent 10-15 s (one crash), beating again, silent from 20 s.
HEARTBEAT_STEPS = {
    "back_while_silent": [(10.25, -HOUR)],
    "back_before_second_crash": [(20.25, -HOUR)],
    "forward_while_alive": [(4.93, HOUR)],
    "forward_while_silent": [(10.25, HOUR)],
    "repeated": [(4.93, HOUR), (10.25, -HOUR), (17.03, HOUR), (20.25, -2 * HOUR)],
}


def _run_heartbeat_monitor(monkeypatch, steps):
    clock = SteppedTime(steps)
    monkeypatch.setattr(heartbeat_monitor, "time", clock)
    node = heartbeat_monitor.HeartbeatMonitor()
    try:
        node.trigger_configure()
        faults, health = Recorder(clock), Recorder(clock)
        node._fault_pub, node._health_pub = faults, health
        beat = heartbeat_monitor.String(data="nodeA")
        for tick in range(500):  # 25 s in 50 ms ticks
            silent = 200 <= tick < 300 or tick >= 400
            if tick % 2 == 0 and not silent:
                node._on_heartbeat(beat)
            if tick % 10 == 9:
                node._check_heartbeats()
                node._publish_health()
            clock.advance(0.05)
        return (
            [(round(t, 3), m.detail) for t, m in faults.sent],
            [(round(t, 3), m.status[0].level) for t, m in health.sent],
        )
    finally:
        node._fault_pub = node._health_pub = None
        node.destroy_node()


@pytest.mark.parametrize("steps", HEARTBEAT_STEPS.values(), ids=HEARTBEAT_STEPS.keys())
def test_heartbeat_monitor_reports_the_same_crashes(monkeypatch, steps):
    control = _run_heartbeat_monitor(monkeypatch, [])
    assert len(control[0]) == 2, "control must see both crashes"
    assert control[1][0][1] == DiagnosticStatus.OK
    assert _run_heartbeat_monitor(monkeypatch, steps) == control


# ── AnomalyDetector after a freeze ───────────────────────────────────────────

@pytest.fixture
def frozen_detector(monkeypatch):
    """advance(seconds), freeze(seconds), sample(value) and the emission times."""
    clock = SteppedTime()
    monkeypatch.setattr(anomaly_detector, "time", clock)
    node = anomaly_detector.AnomalyDetector()
    node.trigger_configure()
    faults = Recorder(clock)
    node._fault_pub = faults

    def freeze(seconds):
        clock.advance(seconds)
        node.on_resumed(seconds)

    yield clock.advance, freeze, lambda v: node._process_sample("rate", v), faults
    node._fault_pub = None
    node.destroy_node()


@pytest.mark.parametrize("pauses", [(7.0,), (7.0, 0.4)], ids=["one_freeze", "two_freezes"])
def test_late_redelivery_does_not_lengthen_an_anomaly(frozen_detector, pauses):
    """The rest of a brief anomaly arrives 3 s after the resume, as under FastDDS."""
    advance, freeze, sample, faults = frozen_detector
    sample(math.nan)
    for seconds in pauses:
        advance(0.3)
        freeze(seconds)
    advance(3.0)
    for value in (math.nan, math.nan, 10.0, 10.1):
        sample(value)
    assert faults.times == []


def test_repeated_stalls_do_not_hide_a_lasting_anomaly(frozen_detector):
    advance, freeze, sample, faults = frozen_detector
    for _ in range(3):
        for _ in range(4):
            sample(math.nan)
            advance(0.5)
        freeze(0.3)
    assert faults.times
