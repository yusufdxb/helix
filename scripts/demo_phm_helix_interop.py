#!/usr/bin/env python3
"""Offline/simulated demo: Policy Health Monitor (PHM) -> HELIX supervision.

Runs entirely without ROS 2 or a PHM binary. Feeds a synthetic PHM advisory
JSONL stream (or a user-supplied JSONL file) through `PhmHelixAdvisorySupervisor`
and writes a structured HELIX supervision trace JSONL file suitable for offline
audit or BlackBoxRS flight-recorder ingestion.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import List

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "src" / "helix_diagnosis"))

from helix_diagnosis.phm_bridge import (  # noqa: E402
    PHM_SCHEMA_VERSION,
    PhmHelixAdvisorySupervisor,
    load_phm_jsonl,
    parse_phm_verdict,
)


def default_demo_records() -> List[dict]:
    """Synthetic scenario covering healthy -> degraded escalation -> recovery -> critical latch."""
    return [
        {
            "schema_version": PHM_SCHEMA_VERSION,
            "timestamp": 100.0,
            "policy_id": "go2_walk_v3",
            "verdict": "HEALTHY",
            "confidence": 0.99,
            "drift_score": 0.12,
            "reason": "nominal action distribution",
            "advisory_only": True,
        },
        {
            "schema_version": PHM_SCHEMA_VERSION,
            "timestamp": 101.0,
            "policy_id": "go2_walk_v3",
            "verdict": "DEGRADED",
            "confidence": 0.87,
            "drift_score": 2.40,
            "reason": "action entropy rising (1/3)",
            "advisory_only": True,
        },
        {
            "schema_version": PHM_SCHEMA_VERSION,
            "timestamp": 102.0,
            "policy_id": "go2_walk_v3",
            "verdict": "DEGRADED",
            "confidence": 0.89,
            "drift_score": 3.10,
            "reason": "action entropy rising (2/3)",
            "advisory_only": True,
        },
        {
            "schema_version": PHM_SCHEMA_VERSION,
            "timestamp": 103.0,
            "policy_id": "go2_walk_v3",
            "verdict": "DEGRADED",
            "confidence": 0.93,
            "drift_score": 4.25,
            "reason": "sustained policy drift (3/3 -> R1 simulated hold)",
            "advisory_only": True,
        },
        {
            "schema_version": PHM_SCHEMA_VERSION,
            "timestamp": 105.0,
            "policy_id": "go2_walk_v3",
            "verdict": "HEALTHY",
            "confidence": 0.96,
            "drift_score": 0.30,
            "reason": "policy stabilized (clear window started)",
            "advisory_only": True,
        },
        {
            "schema_version": PHM_SCHEMA_VERSION,
            "timestamp": 108.5,
            "policy_id": "go2_walk_v3",
            "verdict": "HEALTHY",
            "confidence": 0.98,
            "drift_score": 0.18,
            "reason": "clear window satisfied -> R2 simulated resume",
            "advisory_only": True,
        },
        {
            "schema_version": PHM_SCHEMA_VERSION,
            "timestamp": 110.0,
            "policy_id": "go2_walk_v3",
            "verdict": "CRITICAL",
            "confidence": 0.99,
            "drift_score": 9.80,
            "reason": "out-of-distribution collapse -> R3 latched hold",
            "advisory_only": True,
        },
        {
            "schema_version": PHM_SCHEMA_VERSION,
            "timestamp": 114.0,
            "policy_id": "go2_walk_v3",
            "verdict": "HEALTHY",
            "confidence": 0.97,
            "drift_score": 0.22,
            "reason": "stream recovered; critical latch awaits operator release",
            "advisory_only": True,
        },
    ]


def main(argv: List[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-jsonl", type=Path, default=None, help="PHM advisory JSONL file")
    parser.add_argument("--output-jsonl", type=Path, default=None, help="Write HELIX trace JSONL")
    parser.add_argument(
        "--operator-release",
        action="store_true",
        help="Issue an explicit simulated operator release at the end if healthy",
    )
    args = parser.parse_args(argv)

    if args.input_jsonl is not None:
        verdicts = load_phm_jsonl(args.input_jsonl)
    else:
        verdicts = [parse_phm_verdict(r) for r in default_demo_records()]

    supervisor = PhmHelixAdvisorySupervisor()
    events = supervisor.process_stream(verdicts)
    if args.operator_release and supervisor.latched and verdicts:
        events.append(
            supervisor.operator_release(verdicts[-1].timestamp + 1.0, operator_id="sim_operator")
        )

    lines = [e.to_json() for e in events]
    if args.output_jsonl is not None:
        args.output_jsonl.parent.mkdir(parents=True, exist_ok=True)
        args.output_jsonl.write_text("\n".join(lines) + "\n", encoding="utf-8")

    summary = {
        "execution_mode": "simulated_offline",
        "verdicts_processed": len(verdicts),
        "trace_events": len(events),
        "final_state": supervisor.state,
        "final_simulated_hold": supervisor.simulated_hold,
        "final_latched": supervisor.latched,
    }
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
