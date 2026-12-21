"""Offline/simulated PHM-to-HELIX interoperability regression tests.

Runs without ROS 2 and without any PHM runtime dependency. Verifies strict
schema parsing, fail-closed rejection of invalid/non-monotonic streams,
bounded recovery rules (R1 sustained degraded escalation, R2 clear-window
resume, R3 critical latching + operator release), and runnable demo CLI.
"""
from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "src" / "helix_diagnosis"))

from helix_diagnosis.phm_bridge import (  # noqa: E402
    ACTION_LOG_ONLY,
    ACTION_RESUME,
    ACTION_STOP,
    HELIX_TRACE_SCHEMA_VERSION,
    PHM_SCHEMA_VERSION,
    AdvisoryRecoveryEnvelope,
    PhmHelixAdvisorySupervisor,
    PhmParseError,
    load_phm_jsonl,
    parse_phm_verdict,
)
from helix_diagnosis.rules import STATE_IDLE, STATE_STOP_AND_HOLD  # noqa: E402


def _rec(ts: float, verdict: str, **extra) -> dict:
    base = {
        "schema_version": PHM_SCHEMA_VERSION,
        "timestamp": ts,
        "policy_id": "go2_walk_v3",
        "verdict": verdict,
        "confidence": 0.95,
        "drift_score": 0.1 if verdict == "HEALTHY" else 5.0,
        "reason": f"test {verdict.lower()}",
        "advisory_only": True,
    }
    base.update(extra)
    return base


def test_parse_rejects_malformed_and_non_finite_records():
    with pytest.raises(PhmParseError):
        parse_phm_verdict({"timestamp": 1.0, "policy_id": "p", "verdict": "MAYBE"})
    with pytest.raises(PhmParseError):
        parse_phm_verdict(_rec(float("nan"), "HEALTHY"))
    with pytest.raises(PhmParseError):
        parse_phm_verdict(_rec(1.0, "HEALTHY", confidence=1.5))
    with pytest.raises(PhmParseError):
        parse_phm_verdict(_rec(1.0, "HEALTHY", drift_score=float("inf")))
    with pytest.raises(PhmParseError):
        parse_phm_verdict({"timestamp": 1.0, "verdict": "HEALTHY"})


def test_sustained_degraded_escalates_and_recovers_after_clear_window():
    sup = PhmHelixAdvisorySupervisor(clear_window_s=3.0, sustained_degraded_trigger=3)

    # First two DEGRADED verdicts stay advisory-only (no hold).
    e1 = sup.process_verdict(parse_phm_verdict(_rec(10.0, "DEGRADED")))
    e2 = sup.process_verdict(parse_phm_verdict(_rec(11.0, "DEGRADED")))
    assert e1.simulated_hold is False and e1.state_after == STATE_IDLE
    assert e2.simulated_hold is False and e2.state_after == STATE_IDLE

    # Third consecutive DEGRADED escalates via R1 to STOP_AND_HOLD.
    e3 = sup.process_verdict(parse_phm_verdict(_rec(12.0, "DEGRADED")))
    assert e3.rule_matched == "R1"
    assert e3.suggested_action == ACTION_STOP
    assert e3.envelope_status == "ACCEPTED"
    assert e3.simulated_hold is True
    assert e3.state_after == STATE_STOP_AND_HOLD

    # Healthy for only 1.5 s does not prematurely resume.
    e4 = sup.process_verdict(parse_phm_verdict(_rec(13.0, "HEALTHY")))
    e5 = sup.process_verdict(parse_phm_verdict(_rec(14.5, "HEALTHY")))
    assert e4.simulated_hold is True
    assert e5.simulated_hold is True

    # Healthy for >= 3.0 s triggers R2 RESUME (exempt from cooldown).
    e6 = sup.process_verdict(parse_phm_verdict(_rec(16.0, "HEALTHY")))
    assert e6.rule_matched == "R2"
    assert e6.suggested_action == ACTION_RESUME
    assert e6.envelope_status == "ACCEPTED"
    assert e6.simulated_hold is False
    assert e6.state_after == STATE_IDLE


def test_critical_verdict_latches_until_healthy_and_operator_release():
    sup = PhmHelixAdvisorySupervisor(clear_window_s=2.0, latch_on_critical=True)

    e_crit = sup.process_verdict(parse_phm_verdict(_rec(20.0, "CRITICAL")))
    assert e_crit.rule_matched == "R3"
    assert e_crit.simulated_hold is True
    assert sup.latched is True

    # Operator release MUST be refused while stream is still not healthy.
    refused = sup.operator_release(21.0, operator_id="op1")
    assert refused.envelope_status == "REJECTED_ACTIVE_FAULT"
    assert sup.simulated_hold is True
    assert sup.latched is True

    # Even after sustained HEALTHY, critical latch blocks auto-resume.
    sup.process_verdict(parse_phm_verdict(_rec(22.0, "HEALTHY")))
    e_still = sup.process_verdict(parse_phm_verdict(_rec(30.0, "HEALTHY")))
    assert e_still.simulated_hold is True
    assert sup.latched is True

    # Explicit operator release succeeds once healthy.
    released = sup.operator_release(31.0, operator_id="op1")
    assert released.envelope_status == "ACCEPTED"
    assert released.simulated_hold is False
    assert sup.state == STATE_IDLE
    assert sup.latched is False


def test_envelope_suppresses_when_disabled_or_disallowed():
    disabled = AdvisoryRecoveryEnvelope(enabled=False)
    sup = PhmHelixAdvisorySupervisor(envelope=disabled)
    ev = sup.process_verdict(parse_phm_verdict(_rec(1.0, "CRITICAL")))
    assert ev.envelope_status == "SUPPRESSED_DISABLED"
    assert ev.simulated_hold is False

    log_only = AdvisoryRecoveryEnvelope(enabled=True, allowed_actions={ACTION_LOG_ONLY})
    sup2 = PhmHelixAdvisorySupervisor(envelope=log_only)
    ev2 = sup2.process_verdict(parse_phm_verdict(_rec(1.0, "CRITICAL")))
    assert ev2.envelope_status == "SUPPRESSED_ALLOWLIST"
    assert ev2.simulated_hold is False


def test_non_monotonic_timestamps_fail_closed():
    sup = PhmHelixAdvisorySupervisor()
    sup.process_verdict(parse_phm_verdict(_rec(10.0, "HEALTHY")))
    with pytest.raises(PhmParseError, match="non-monotonic"):
        sup.process_verdict(parse_phm_verdict(_rec(9.5, "HEALTHY")))


def test_jsonl_roundtrip_and_offline_demo_cli(tmp_path: Path):
    in_jsonl = tmp_path / "phm_stream.jsonl"
    out_jsonl = tmp_path / "helix_trace.jsonl"
    records = [
        _rec(1.0, "HEALTHY"),
        _rec(2.0, "CRITICAL"),
        _rec(6.0, "HEALTHY"),
    ]
    in_jsonl.write_text("\n".join(json.dumps(r) for r in records) + "\n", encoding="utf-8")

    loaded = load_phm_jsonl(in_jsonl)
    assert len(loaded) == 3

    proc = subprocess.run(
        [
            sys.executable,
            str(REPO_ROOT / "scripts" / "demo_phm_helix_interop.py"),
            "--input-jsonl",
            str(in_jsonl),
            "--output-jsonl",
            str(out_jsonl),
            "--operator-release",
        ],
        capture_output=True,
        text=True,
        check=True,
        timeout=15,
    )
    summary = json.loads(proc.stdout)
    assert summary["execution_mode"] == "simulated_offline"
    assert summary["verdicts_processed"] == 3
    assert summary["final_state"] == STATE_IDLE
    assert summary["final_simulated_hold"] is False

    trace_lines = [json.loads(line) for line in out_jsonl.read_text(encoding="utf-8").splitlines()]
    assert len(trace_lines) == 4
    assert all(ev["schema_version"] == HELIX_TRACE_SCHEMA_VERSION for ev in trace_lines)
    assert trace_lines[1]["rule_matched"] == "R3"
    assert trace_lines[1]["simulated_hold"] is True
    assert trace_lines[3]["rule_matched"] == "OPERATOR_RELEASE"
    assert trace_lines[3]["simulated_hold"] is False
