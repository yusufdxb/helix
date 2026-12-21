"""Policy Health Monitor status as a HELIX advisory record. Offline use only.

Input is one phm_msgs/PolicyHealthStatus (topic /phm/health) as a dict, the
form rosidl_runtime_py.message_to_ordereddict gives. Output has the fields of
helix_msgs/FaultEvent, so a PHM opinion can sit in the HELIX fault trail next
to what HELIX measured itself.

Advisory means it can never cause a stop, whatever PHM says:
  - severity is always WARN; every stop rule needs ERROR or CRITICAL
  - the type is ANOMALY and the metric is "phm/<source>", which matches no
    stop prefix, even if PHM names a source "rate_hz/utlidar_cloud"
PHM's own state and suggested action are kept as context and not acted on.

No node in HELIX subscribes to PHM. Nothing here needs ROS or PHM installed.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Optional, Tuple

from helix_diagnosis.rules import SEVERITY_WARN

# Constants of phm_msgs/PolicyHealthStatus; checked against the .msg by a test.
STATES = {0: 'OK', 1: 'DEGRADED', 2: 'INTERVENE', 3: 'STOP'}
ACTIONS = {0: 'NONE', 1: 'LOG_ONLY', 2: 'HOLD', 3: 'STOP_AND_HOLD', 4: 'REWIND'}
FIELDS = ('header', 'state', 'score', 'reason', 'source', 'suggested_action')


class PhmStatusError(ValueError):
    """The record is not a valid phm_msgs/PolicyHealthStatus."""


@dataclass(frozen=True)
class AdvisoryFault:
    """Fields of helix_msgs/FaultEvent."""

    node_name: str
    fault_type: str
    severity: int
    detail: str
    timestamp: float
    context_keys: Tuple[str, ...]
    context_values: Tuple[str, ...]


def _enum(msg: Mapping[str, Any], field: str, names: Mapping[int, str]) -> str:
    value = msg[field]
    if isinstance(value, bool) or not isinstance(value, int) or value not in names:
        raise PhmStatusError(f'{field} must be one of {sorted(names)}, got {value!r}')
    return names[value]


def to_advisory_fault(msg: Mapping[str, Any]) -> Optional[AdvisoryFault]:
    """Convert one PolicyHealthStatus; None when PHM reports OK."""
    if not isinstance(msg, Mapping) or set(msg) != set(FIELDS):
        raise PhmStatusError(f'expected exactly the fields {FIELDS}')
    state = _enum(msg, 'state', STATES)
    action = _enum(msg, 'suggested_action', ACTIONS)
    score = msg['score']
    if isinstance(score, bool) or not isinstance(score, (int, float)) or \
            not math.isfinite(score) or not 0.0 <= score <= 1.0:
        raise PhmStatusError(f'score must be a number in [0, 1], got {score!r}')
    for field in ('reason', 'source'):
        if not isinstance(msg[field], str):
            raise PhmStatusError(f'{field} must be a string')
    try:
        stamp = msg['header']['stamp']
        timestamp = int(stamp['sec']) + int(stamp['nanosec']) / 1e9
    except (KeyError, TypeError, ValueError) as exc:
        raise PhmStatusError('header.stamp needs sec and nanosec') from exc
    if state == 'OK':
        return None
    metric = 'phm/' + (msg['source'] or 'unknown')
    return AdvisoryFault(
        node_name=metric, fault_type='ANOMALY', severity=SEVERITY_WARN,
        detail=f"PHM {state} (advisory): {msg['reason']}", timestamp=timestamp,
        context_keys=('metric_name', 'phm_state', 'phm_suggested_action', 'phm_score'),
        context_values=(metric, state, action, f'{score:.4f}'))
