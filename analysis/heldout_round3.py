#!/usr/bin/env python3
"""Round 3: score the frozen native detector on two sessions nobody tuned on.

Protocol and pass criteria: docs/DETECTOR_EVAL.md, "Round 3". They were
committed before this script was run on the data. Nothing is selected here.

  analysis/heldout_round3.py --eval-bin build/helix_sensing_cpp/helix_detector_eval
"""
from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import List

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import detector_eval as de  # noqa: E402

CAPTURES = {
    "oct09_passive_with_motion": HERE / "data" / "metrics_oct09_passive.json",
    "oct17_evening_passive_lying": HERE / "data" / "metrics_oct17_evening_passive.json",
}
POSE = "pose/displacement_rate_m_s"
ABS_FLOORS = (0.005, 0.01, 0.02)


@dataclass(frozen=True)
class AbsCfg(de.Cfg):
    std_floor_abs: float = 0.0

    def argv(self) -> List[str]:
        return super().argv() + [f"std_floor_abs={self.std_floor_abs}"]


def native(name: str, floor: float = 0.0) -> AbsCfg:
    """DETECTOR_OVERRIDES of helix_native.launch.py."""
    return AbsCfg(name, freeze_baseline=1, std_floor_rel=0.02, min_anomaly_duration_s=1.0,
                  duration_tolerance_s=0.25, anchor_tolerance_rel=0.1, std_floor_abs=floor)


def verdict(r: dict) -> dict:
    """Criterion A."""
    fc = sum(m["false_clears_during_fault"]
             for part in ("detection", "recovery") for m in r[part].values())
    checks = {
        "zero_stop_false_alarms": r["stop_false_alarm_episodes"] == 0,
        "tpr_at_least_0.95_every_model": all(m["tpr"] >= 0.95 for m in r["detection"].values()),
        "zero_false_clears": fc == 0,
    }
    return {"checks": checks, "passed": all(checks.values())}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--eval-bin", required=True)
    ap.add_argument("--out", type=Path,
                    default=HERE / "results" / "detector_eval_round3_heldout.json")
    a = ap.parse_args()
    held = [(n, de.load(p)) for n, p in CAPTURES.items()]
    cfgs = [de.Cfg("shipped_z4_w60"),
            de.Cfg("proposed_z3.5_w120", zscore_threshold=3.5, window_size=120),
            native("native")] + [native(f"native_abs{f}", f) for f in ABS_FLOORS]
    res = {c.name: de.evaluate(a.eval_bin, c, held) for c in cfgs}
    base = res["native"]

    def pose(r: dict, cap: str) -> int:
        return r["false_alarms"][cap]["by_metric"].get(POSE, 0)

    lying = "oct17_evening_passive_lying"
    floors = {}
    for f in ABS_FLOORS:
        r = res[f"native_abs{f}"]
        n0, n1 = pose(base, lying), pose(r, lying)
        same = (r["detection"] == base["detection"] and r["recovery"] == base["recovery"] and
                r["stop_false_alarm_episodes"] == base["stop_false_alarm_episodes"])
        floors[str(f)] = {
            "pose_records": {c: [pose(base, c), pose(r, c)] for c in CAPTURES},
            "rate_results_unchanged": same,
            "passed": bool(same and n0 >= 20 and n1 <= 0.5 * n0),
        }
    report = {
        "protocol": "docs/DETECTOR_EVAL.md, Round 3; scored once, nothing selected",
        "heldout": res,
        "criterion_a_native_config": verdict(base),
        "criterion_b_std_floor_abs": floors,
    }
    a.out.write_text(json.dumps(report, indent=1) + "\n")
    print(json.dumps({k: report[k] for k in
                      ("criterion_a_native_config", "criterion_b_std_floor_abs")}, indent=1))
    for n, r in res.items():
        print(n, "stop FA", r["stop_false_alarm_episodes"], "of", r["idle_hours"], "h;",
              {k: f"{v['detected']}/{v['n']}" for k, v in r["detection"].items()},
              {c: v["by_metric"] for c, v in r["false_alarms"].items()})
    return 0


if __name__ == "__main__":
    sys.exit(main())
