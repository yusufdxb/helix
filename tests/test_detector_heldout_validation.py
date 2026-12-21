"""Regression tests for the independent held-out detector evaluation contract.

Guards against data leakage between DEV and HELD-OUT captures, pins the
independent held-out comparison (shipped vs proposed 3.5/120 vs chosen
frozen-baseline native config), verifies pure-Python CDR bag loading, and
ensures helix_native.launch.py DETECTOR_OVERRIDES stays synchronized with the
held-out-validated configuration.
"""
from __future__ import annotations

import ast
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "analysis"))

import detector_eval  # noqa: E402

HELDOUT_REPORT = REPO_ROOT / "analysis" / "results" / "detector_eval_round2_heldout.json"
NATIVE_LAUNCH = (
    REPO_ROOT / "src" / "helix_bringup" / "launch" / "helix_native.launch.py"
)


def _load_detector_overrides_ast() -> dict:
    """Extract DETECTOR_OVERRIDES literal from helix_native.launch.py without ROS."""
    tree = ast.parse(NATIVE_LAUNCH.read_text(encoding="utf-8"))
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == "DETECTOR_OVERRIDES":
                    return ast.literal_eval(node.value)
    raise AssertionError("DETECTOR_OVERRIDES not found in helix_native.launch.py")


def test_dev_and_heldout_captures_are_strictly_disjoint():
    report = json.loads(HELDOUT_REPORT.read_text(encoding="utf-8"))
    dev_caps = set(report["dev_sources"])
    heldout_caps = set(report["heldout_sources"])
    assert dev_caps, "DEV sources must be non-empty"
    assert heldout_caps, "HELD-OUT sources must be non-empty"
    assert dev_caps.isdisjoint(heldout_caps), (
        f"Data leakage: captures appear in both DEV and HELD-OUT: {dev_caps & heldout_caps}"
    )


def test_heldout_comparison_confirms_chosen_and_rejects_proposed():
    report = json.loads(HELDOUT_REPORT.read_text(encoding="utf-8"))
    heldout = report["heldout"]
    chosen_name = report["chosen_on_dev"]

    shipped = heldout["shipped_z4_w60"]
    proposed = heldout["proposed_z3.5_w120"]
    chosen = heldout[chosen_name]

    # Proposed 3.5/120 failed independent held-out with a stop-metric false alarm.
    assert proposed["stop_false_alarm_episodes"] >= 1
    proposed_all_fa = sum(v["all_fault_episodes"] for v in proposed["false_alarms"].values())
    assert proposed_all_fa >= 2

    # Both legacy configs self-mask sustained faults into false clears during faults.
    shipped_false_clears = sum(
        m["false_clears_during_fault"] for m in shipped["detection"].values()
    )
    proposed_false_clears = sum(
        m["false_clears_during_fault"] for m in proposed["detection"].values()
    )
    assert shipped_false_clears > 0
    assert proposed_false_clears > 0

    # Chosen native config passes held-out cleanly with zero false alarms and zero false clears.
    assert chosen["stop_false_alarm_episodes"] == 0
    assert sum(v["all_fault_episodes"] for v in chosen["false_alarms"].values()) == 0
    assert sum(m["false_clears_during_fault"] for m in chosen["detection"].values()) == 0
    for model, expected in (
        ("collapse_50", 120),
        ("collapse_75", 120),
        ("death", 120),
        ("death_s1", 120),
        ("drift_70", 120),
        ("slowdrift_70", 44),
    ):
        m = chosen["detection"][model]
        assert m["detected"] == expected and m["n"] == expected, (model, m)
    for model in ("collapse_50", "death_s1"):
        rec = chosen["recovery"][model]
        assert rec["cleared"] == rec["n"] and rec["n"] == 120


def test_native_launch_detector_overrides_match_heldout_chosen():
    report = json.loads(HELDOUT_REPORT.read_text(encoding="utf-8"))
    chosen_cfg = report["heldout"][report["chosen_on_dev"]]["config"]
    overrides = _load_detector_overrides_ast()
    for key, expected in chosen_cfg.items():
        if key in ("name", "clear_zscore"):
            continue
        assert key in overrides, f"missing key '{key}' in DETECTOR_OVERRIDES"
        actual = overrides[key]
        if isinstance(actual, bool):
            assert int(actual) == int(expected), (key, actual, expected)
        else:
            assert actual == expected, (key, actual, expected)


def test_ros_free_cdr_bag_loader_reads_a_recorded_bag():
    bag_dir = (
        REPO_ROOT / "hardware_eval_20261006" / "bags" / "loaded_standing_observe")
    samples = detector_eval.load_bag(bag_dir)
    assert len(samples) > 1000
    metrics = {m for _, m, _ in samples}
    assert "rate_hz/utlidar_cloud" in metrics
    assert "rate_hz/utlidar_robot_odom" in metrics


ROUND3 = REPO_ROOT / "analysis" / "results" / "detector_eval_round3_heldout.json"


def test_round3_verdicts_follow_from_the_scores():
    import heldout_round3
    report = json.loads(ROUND3.read_text(encoding="utf-8"))
    native = report["heldout"]["native"]
    assert report["criterion_a_native_config"] == heldout_round3.verdict(native)
    assert report["criterion_a_native_config"]["passed"]
    assert not any(v["passed"] for v in report["criterion_b_std_floor_abs"].values())
    # Round 3 scored what the launch file ships, and std_floor_abs stays off.
    overrides = _load_detector_overrides_ast()
    assert "std_floor_abs" not in overrides
    for key, value in native["config"].items():
        if key in overrides:
            assert overrides[key] == value, key


def test_round3_shares_no_capture_with_earlier_rounds():
    import heldout_round3
    used = json.loads(HELDOUT_REPORT.read_text(encoding="utf-8"))
    assert not set(heldout_round3.CAPTURES) & set(used["dev_sources"] + used["heldout_sources"])
    digests = {json.loads(p.read_text())["raw_sha256"]
               for p in (REPO_ROOT / "analysis" / "data").glob("metrics_oct*.json")}
    assert len(digests) == 5
