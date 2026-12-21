"""Offline/simulated Policy Health Monitor (PHM) to HELIX supervision adapter.

Cleanly decoupled from any PHM runtime or binary and from ROS 2 (no rclpy
dependency). Consumes versioned JSONL advisory health verdicts produced by a
Policy Health Monitor, translates them into HELIX-compatible FaultEvent shapes,
evaluates HELIX's deterministic diagnosis rules, and enforces bounded recovery
envelope semantics in advisory/simulated mode.

Boundary: this module is offline/simulated advisory supervision only. It never
commands physical actuators or claims hardware validation.
"""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple

from helix_diagnosis.rules import (
    ANOMALY_CLEAR_WINDOW_SECONDS,
    SEVERITY_CRITICAL,
    SEVERITY_ERROR,
    SEVERITY_WARN,
    STATE_IDLE,
    STATE_STOP_AND_HOLD,
    HintShape,
    evaluate,
)

PHM_SCHEMA_VERSION = "phm.advisory.v1"
HELIX_TRACE_SCHEMA_VERSION = "helix.supervision.v1"

ACTION_STOP = "STOP_AND_HOLD"
ACTION_RESUME = "RESUME"
ACTION_LOG_ONLY = "LOG_ONLY"
DEFAULT_ALLOWED_ACTIONS = frozenset({ACTION_STOP, ACTION_RESUME, ACTION_LOG_ONLY})

_HEALTHY_VERDICTS = frozenset({"HEALTHY", "NOMINAL", "OK", "PASS"})
_DEGRADED_VERDICTS = frozenset({"WARN", "WARNING", "DEGRADED", "CAUTION"})
_CRITICAL_VERDICTS = frozenset({"CRITICAL", "UNSAFE", "FAULT", "FAIL", "EMERGENCY"})


class PhmParseError(ValueError):
    """Raised when a PHM advisory record fails strict schema validation."""


@dataclass(frozen=True)
class PhmVerdict:
    """Normalized Policy Health Monitor advisory verdict."""

    timestamp: float
    policy_id: str
    verdict: str  # HEALTHY | DEGRADED | CRITICAL
    raw_verdict: str
    confidence: float = 1.0
    drift_score: float = 0.0
    reason: str = ""
    advisory_only: bool = True
    metrics: Dict[str, float] = field(default_factory=dict)
    schema_version: str = PHM_SCHEMA_VERSION


@dataclass(frozen=True)
class FaultShape:
    """ROS-free equivalent of helix_msgs/FaultEvent."""

    node_name: str
    fault_type: str
    severity: int
    detail: str
    timestamp: float
    context_keys: Tuple[str, ...]
    context_values: Tuple[str, ...]


@dataclass(frozen=True)
class ContextShape:
    """ROS-free equivalent of the context snapshot consumed by rules.evaluate()."""

    anomaly_clear_seconds: float = 0.0


@dataclass(frozen=True)
class AdvisoryEnvelopeDecision:
    """Result of evaluating a RecoveryHint against bounded recovery guarantees."""

    status: str  # ACCEPTED | SUPPRESSED_DISABLED | SUPPRESSED_ALLOWLIST | SUPPRESSED_COOLDOWN
    simulated_hold_asserted: bool
    reason: str


@dataclass(frozen=True)
class SupervisionTraceEvent:
    """Structured audit record emitted per processed PHM verdict.

    Serialized as JSONL for offline analysis or downstream flight-recorder
    ingestion (e.g. BlackBoxRS deterministic replay bundles).
    """

    schema_version: str
    execution_mode: str
    timestamp: float
    policy_id: str
    phm_verdict: str
    drift_score: float
    confidence: float
    state_before: str
    state_after: str
    fault_type: Optional[str]
    fault_severity: int
    rule_matched: Optional[str]
    suggested_action: Optional[str]
    envelope_status: Optional[str]
    simulated_hold: bool
    reason: str

    def to_json(self) -> str:
        return json.dumps(asdict(self), sort_keys=True)


def _require_finite(name: str, value: Any) -> float:
    try:
        out = float(value)
    except (TypeError, ValueError) as exc:
        raise PhmParseError(f"field '{name}' must be numeric, got {value!r}") from exc
    if not math.isfinite(out):
        raise PhmParseError(f"field '{name}' must be finite, got {value!r}")
    return out


def parse_phm_verdict(record: Dict[str, Any]) -> PhmVerdict:
    """Validate and normalize a raw PHM advisory dictionary.

    Accepts canonical field names and common aliases (`ts`/`timestamp`,
    `source`/`policy_id`, `state`/`status`/`verdict`, `score`/`drift_score`).
    Rejects non-finite numbers and unrecognized verdicts (fail-closed).
    """
    if not isinstance(record, dict):
        raise PhmParseError(f"PHM verdict must be a JSON object, got {type(record).__name__}")

    raw_ts = record.get("timestamp", record.get("ts"))
    if raw_ts is None:
        raise PhmParseError("missing required 'timestamp' (or 'ts') field")
    ts = _require_finite("timestamp", raw_ts)

    policy_id = str(record.get("policy_id", record.get("source", ""))).strip()
    if not policy_id:
        raise PhmParseError("missing required 'policy_id' (or 'source') field")

    raw_verdict_val = record.get("verdict", record.get("state", record.get("status")))
    if raw_verdict_val is None or not str(raw_verdict_val).strip():
        raise PhmParseError("missing required 'verdict' field")
    raw_verdict = str(raw_verdict_val).strip().upper()

    if raw_verdict in _HEALTHY_VERDICTS:
        norm = "HEALTHY"
    elif raw_verdict in _DEGRADED_VERDICTS:
        norm = "DEGRADED"
    elif raw_verdict in _CRITICAL_VERDICTS:
        norm = "CRITICAL"
    else:
        raise PhmParseError(f"unrecognized PHM verdict: {raw_verdict!r}")

    confidence = _require_finite("confidence", record.get("confidence", 1.0))
    if not (0.0 <= confidence <= 1.0):
        raise PhmParseError(f"confidence must be in [0.0, 1.0], got {confidence}")

    drift_score = _require_finite(
        "drift_score", record.get("drift_score", record.get("score", 0.0))
    )

    raw_metrics = record.get("metrics") or {}
    if not isinstance(raw_metrics, dict):
        raise PhmParseError("'metrics' must be an object when present")
    metrics: Dict[str, float] = {}
    for k, v in raw_metrics.items():
        metrics[str(k)] = _require_finite(f"metrics.{k}", v)

    return PhmVerdict(
        timestamp=ts,
        policy_id=policy_id,
        verdict=norm,
        raw_verdict=raw_verdict,
        confidence=confidence,
        drift_score=drift_score,
        reason=str(record.get("reason", record.get("detail", ""))),
        advisory_only=bool(record.get("advisory_only", True)),
        metrics=metrics,
        schema_version=str(record.get("schema_version", PHM_SCHEMA_VERSION)),
    )


def load_phm_jsonl(path: Path) -> List[PhmVerdict]:
    """Read and strictly validate a JSONL stream of PHM advisory verdicts."""
    verdicts: List[PhmVerdict] = []
    for lineno, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        stripped = line.strip()
        if not stripped:
            continue
        try:
            obj = json.loads(stripped)
            verdicts.append(parse_phm_verdict(obj))
        except (json.JSONDecodeError, PhmParseError) as exc:
            raise PhmParseError(f"{path}:{lineno}: {exc}") from exc
    return verdicts


class AdvisoryRecoveryEnvelope:
    """ROS-free mirror of helix_recovery.SafetyEnvelope for simulated supervision.

    Preserves the exact safety invariants:
    - disabled envelope suppresses all actions;
    - actions outside allowed_actions are suppressed;
    - RESUME is exempt from cooldown and never writes a cooldown bucket;
    - a STOP arriving while not currently holding is never cooled down.
    """

    def __init__(
        self,
        enabled: bool = True,
        cooldown_seconds: float = 5.0,
        allowed_actions: Optional[Iterable[str]] = None,
    ) -> None:
        if cooldown_seconds < 0.0 or not math.isfinite(cooldown_seconds):
            raise ValueError(f"cooldown_seconds must be finite and >= 0, got {cooldown_seconds}")
        self.enabled = enabled
        self.cooldown_seconds = cooldown_seconds
        self.allowed_actions = frozenset(
            DEFAULT_ALLOWED_ACTIONS if allowed_actions is None else allowed_actions
        )
        self._last_action_time: Dict[str, float] = {}

    def evaluate(
        self, action: str, fault_key: str, now: float, holding: bool
    ) -> AdvisoryEnvelopeDecision:
        if not self.enabled:
            return AdvisoryEnvelopeDecision(
                "SUPPRESSED_DISABLED", holding, "advisory recovery envelope disabled"
            )
        if action not in self.allowed_actions:
            return AdvisoryEnvelopeDecision(
                "SUPPRESSED_ALLOWLIST", holding, f"{action} not in allowlist"
            )
        if action != ACTION_RESUME:
            last = self._last_action_time.get(fault_key)
            in_cooldown = last is not None and (now - last) < self.cooldown_seconds
            if in_cooldown and (holding or action != ACTION_STOP):
                return AdvisoryEnvelopeDecision(
                    "SUPPRESSED_COOLDOWN",
                    holding,
                    f"cooldown active for {fault_key} ({now - last:.2f}s)",
                )
            self._last_action_time[fault_key] = now

        next_hold = holding
        if action == ACTION_STOP:
            next_hold = True
        elif action == ACTION_RESUME:
            next_hold = False
        return AdvisoryEnvelopeDecision("ACCEPTED", next_hold, f"action {action} accepted")


class PhmHelixAdvisorySupervisor:
    """Offline/simulated HELIX supervisor driven by PHM advisory verdicts.

    Mapping policy:
    - HEALTHY: resets degraded streak; once healthy for `clear_window_s` while
      holding (and not latched), feeds HELIX rule R2 to emit a bounded RESUME.
    - DEGRADED: emits WARN-level ANOMALY (advisory audit trail only) until
      `sustained_degraded_trigger` consecutive degraded verdicts occur, at which
      point it escalates to an R1-compatible `rate_hz/utlidar_phm_policy` ERROR
      fault (configurable via `escalate_sustained_degraded`).
    - CRITICAL: emits a CRITICAL `LOG_PATTERN` fault that matches HELIX rule R3
      (`STOP_AND_HOLD`). When `latch_on_critical` is True (matching native
      SupervisorCore semantics for R3), automatic RESUME is blocked until an
      explicit `operator_release()` call after the stream returns HEALTHY.
    """

    def __init__(
        self,
        *,
        envelope: Optional[AdvisoryRecoveryEnvelope] = None,
        clear_window_s: float = ANOMALY_CLEAR_WINDOW_SECONDS,
        sustained_degraded_trigger: int = 3,
        escalate_sustained_degraded: bool = True,
        latch_on_critical: bool = True,
    ) -> None:
        if clear_window_s < 0.0 or not math.isfinite(clear_window_s):
            raise ValueError(f"clear_window_s must be finite and >= 0, got {clear_window_s}")
        if sustained_degraded_trigger <= 0:
            raise ValueError("sustained_degraded_trigger must be > 0")
        self.envelope = envelope if envelope is not None else AdvisoryRecoveryEnvelope()
        self.clear_window_s = clear_window_s
        self.sustained_degraded_trigger = sustained_degraded_trigger
        self.escalate_sustained_degraded = escalate_sustained_degraded
        self.latch_on_critical = latch_on_critical

        self.state: str = STATE_IDLE
        self.simulated_hold: bool = False
        self.latched: bool = False
        self._degraded_streak: int = 0
        self._healthy_since: Optional[float] = None
        self._last_timestamp: Optional[float] = None
        self.trace: List[SupervisionTraceEvent] = []

    def verdict_to_fault(self, v: PhmVerdict) -> Optional[FaultShape]:
        """Convert a normalized PHM verdict into a HELIX FaultShape, or None."""
        base_keys = (
            "source",
            "policy_id",
            "phm_verdict",
            "drift_score",
            "confidence",
            "advisory_only",
            "execution_mode",
        )
        base_vals = (
            "phm_advisory",
            v.policy_id,
            v.verdict,
            f"{v.drift_score:.4f}",
            f"{v.confidence:.4f}",
            "true" if v.advisory_only else "false",
            "simulated_offline",
        )
        if v.verdict == "HEALTHY":
            return None
        if v.verdict == "CRITICAL":
            return FaultShape(
                node_name=f"phm/{v.policy_id}",
                fault_type="LOG_PATTERN",
                severity=SEVERITY_CRITICAL,
                detail=f"PHM CRITICAL verdict for '{v.policy_id}': {v.reason or 'policy unsafe'}",
                timestamp=v.timestamp,
                context_keys=base_keys,
                context_values=base_vals,
            )
        # DEGRADED
        if self.escalate_sustained_degraded and self._degraded_streak >= self.sustained_degraded_trigger:
            return FaultShape(
                node_name=f"phm/{v.policy_id}",
                fault_type="ANOMALY",
                severity=SEVERITY_ERROR,
                detail=(
                    f"PHM sustained DEGRADED ({self._degraded_streak} consecutive) "
                    f"for '{v.policy_id}': {v.reason or 'drift exceeded'}"
                ),
                timestamp=v.timestamp,
                context_keys=("metric_name",) + base_keys,
                context_values=(f"rate_hz/utlidar_phm_{v.policy_id}",) + base_vals,
            )
        return FaultShape(
            node_name=f"phm/{v.policy_id}",
            fault_type="ANOMALY",
            severity=SEVERITY_WARN,
            detail=f"PHM DEGRADED advisory for '{v.policy_id}': {v.reason or 'minor drift'}",
            timestamp=v.timestamp,
            context_keys=("metric_name",) + base_keys,
            context_values=(f"phm/{v.policy_id}/drift_score",) + base_vals,
        )

    def process_verdict(self, verdict: PhmVerdict) -> SupervisionTraceEvent:
        """Process one PHM advisory verdict and return its supervision audit record."""
        if self._last_timestamp is not None and verdict.timestamp < self._last_timestamp:
            raise PhmParseError(
                f"non-monotonic PHM timestamp: {verdict.timestamp} < {self._last_timestamp}"
            )
        self._last_timestamp = verdict.timestamp
        state_before = self.state

        if verdict.verdict == "HEALTHY":
            self._degraded_streak = 0
            if self._healthy_since is None:
                self._healthy_since = verdict.timestamp
            clear_elapsed = verdict.timestamp - self._healthy_since
        elif verdict.verdict == "DEGRADED":
            self._degraded_streak += 1
            self._healthy_since = None
            clear_elapsed = 0.0
        else:  # CRITICAL
            self._degraded_streak = 0
            self._healthy_since = None
            clear_elapsed = 0.0

        fault = self.verdict_to_fault(verdict)
        hint: Optional[HintShape] = None
        decision: Optional[AdvisoryEnvelopeDecision] = None
        reason = verdict.reason or verdict.verdict.lower()

        if fault is not None:
            hint = evaluate(fault, ContextShape(anomaly_clear_seconds=0.0), self.state)
            if hint is not None:
                decision = self.envelope.evaluate(
                    hint.suggested_action,
                    fault.fault_type,
                    verdict.timestamp,
                    holding=self.simulated_hold,
                )
                reason = decision.reason
                if decision.status == "ACCEPTED" and hint.suggested_action == ACTION_STOP:
                    self.state = STATE_STOP_AND_HOLD
                    self.simulated_hold = True
                    if verdict.verdict == "CRITICAL" and self.latch_on_critical:
                        self.latched = True
        elif self.state == STATE_STOP_AND_HOLD:
            if self.latched:
                reason = "critical hold latched; awaiting explicit operator release"
            elif clear_elapsed >= self.clear_window_s:
                effective_clear = max(clear_elapsed, ANOMALY_CLEAR_WINDOW_SECONDS)
                hint = evaluate(None, ContextShape(anomaly_clear_seconds=effective_clear), self.state)
                if hint is not None:
                    decision = self.envelope.evaluate(
                        hint.suggested_action,
                        "RESUME",
                        verdict.timestamp,
                        holding=self.simulated_hold,
                    )
                    reason = decision.reason
                    if decision.status == "ACCEPTED" and hint.suggested_action == ACTION_RESUME:
                        self.state = STATE_IDLE
                        self.simulated_hold = False

        event = SupervisionTraceEvent(
            schema_version=HELIX_TRACE_SCHEMA_VERSION,
            execution_mode="simulated_offline",
            timestamp=verdict.timestamp,
            policy_id=verdict.policy_id,
            phm_verdict=verdict.verdict,
            drift_score=verdict.drift_score,
            confidence=verdict.confidence,
            state_before=state_before,
            state_after=self.state,
            fault_type=fault.fault_type if fault else None,
            fault_severity=fault.severity if fault else 0,
            rule_matched=hint.rule_matched if hint else None,
            suggested_action=hint.suggested_action if hint else None,
            envelope_status=decision.status if decision else None,
            simulated_hold=self.simulated_hold,
            reason=reason,
        )
        self.trace.append(event)
        return event

    def operator_release(self, timestamp: float, operator_id: str) -> SupervisionTraceEvent:
        """Explicit operator release for a latched CRITICAL hold.

        Refuses release if the stream has not returned to HEALTHY (fail-closed).
        """
        if not operator_id or not operator_id.strip():
            raise ValueError("operator_id is required for explicit release")
        state_before = self.state
        if self.state != STATE_STOP_AND_HOLD:
            reason = "no active hold to release"
            status = "NOOP"
        elif self._healthy_since is None:
            reason = "refused operator release: PHM stream is not currently HEALTHY"
            status = "REJECTED_ACTIVE_FAULT"
        else:
            decision = self.envelope.evaluate(
                ACTION_RESUME, "OPERATOR_RELEASE", timestamp, holding=self.simulated_hold
            )
            status = decision.status
            reason = f"operator '{operator_id}' release: {decision.reason}"
            if decision.status == "ACCEPTED":
                self.latched = False
                self.state = STATE_IDLE
                self.simulated_hold = False

        event = SupervisionTraceEvent(
            schema_version=HELIX_TRACE_SCHEMA_VERSION,
            execution_mode="simulated_offline",
            timestamp=timestamp,
            policy_id="operator",
            phm_verdict="OPERATOR_RELEASE",
            drift_score=0.0,
            confidence=1.0,
            state_before=state_before,
            state_after=self.state,
            fault_type=None,
            fault_severity=0,
            rule_matched="OPERATOR_RELEASE",
            suggested_action=ACTION_RESUME,
            envelope_status=status,
            simulated_hold=self.simulated_hold,
            reason=reason,
        )
        self.trace.append(event)
        return event

    def process_stream(self, verdicts: Iterable[PhmVerdict]) -> List[SupervisionTraceEvent]:
        """Process an ordered iterable of PHM verdicts and return all emitted trace events."""
        return [self.process_verdict(v) for v in verdicts]
