#!/usr/bin/env python3
"""Reduce a private recording to the 2 Hz /helix/metrics stream the detector reads.

Raw robot recordings are not published. What is published is this reduction:
one scalar per metric every 0.5 s, which is exactly the detector's input and
all that analysis/detector_eval.py needs.

  derive_metrics.py bag <rosbag2 dir> --out analysis/data/<name>.json
      The /helix/metrics messages HELIX itself published on the robot.

  derive_metrics.py records <records.jsonl> --out analysis/data/<name>.json
      For recordings made by the BlackBoxRS recorder while HELIX was not
      running. Rates are rebuilt from the recorder's monotonic receive times
      with the native rate monitor's estimator ((n-1)/span over 5 s, NaN when
      the newest arrival is older than 1 s, one value every 0.5 s). The pose
      metric applies the shipped DisplacementTracker to /utlidar/robot_odom
      positions. The live monitor reads /utlidar/robot_pose, which these
      recordings do not have, so the pose metric is a proxy.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path
from typing import Dict, List, Tuple

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "analysis"))
sys.path.insert(0, str(REPO / "src" / "helix_adapter"))

from helix_adapter.pose_drift import DisplacementTracker  # noqa: E402
from helix_adapter.rate_window import RateWindow  # noqa: E402

WINDOW_S, PERIOD_S, STALE_S = 5.0, 0.5, 1.0
RATE_TOPICS = ("/utlidar/robot_odom", "/sportmodestate", "/lf/sportmodestate")
ODOM = "/utlidar/robot_odom"
POSE_METRIC = "pose/displacement_rate_m_s"

Series = Dict[str, List[Tuple[float, float]]]


def metric_name(topic: str) -> str:
    return "rate_hz/" + topic.replace("/", "_").lstrip("_")


def from_records(path: Path) -> Series:
    arrivals: Dict[str, List[float]] = {t: [] for t in RATE_TOPICS}
    odom: List[Tuple[float, float, float, float]] = []
    with path.open() as fh:
        for line in fh:
            if '"kind":"msg"' not in line[:20]:
                continue
            rec = json.loads(line)
            topic = rec["topic"]
            if topic not in arrivals:
                continue
            t = rec["t_mono_ns"] / 1e9
            arrivals[topic].append(t)
            if topic == ODOM:
                p = rec["data"]["pose"]["pose"]["position"]
                odom.append((t, p["x"], p["y"], p["z"]))
    first = min(a[0] for a in arrivals.values() if a)
    last = max(a[-1] for a in arrivals.values() if a)
    ticks = [first + PERIOD_S * k for k in range(1, int((last - first) / PERIOD_S) + 1)]
    out: Series = {}
    now = [0.0]
    for topic, times in arrivals.items():
        window, i, series = RateWindow(WINDOW_S, clock=lambda: now[0]), 0, []
        for tick in ticks:
            while i < len(times) and times[i] <= tick:
                now[0] = times[i]
                window.record()
                i += 1
            now[0] = tick
            fresh = i > 0 and tick - times[i - 1] <= STALE_S
            series.append((tick - first, window.rate_or_nan() if fresh else math.nan))
        out[metric_name(topic)] = series
    tracker, i, series = DisplacementTracker(), 0, []
    for tick in ticks:
        while i < len(odom) and odom[i][0] <= tick:
            t, x, y, z = odom[i]
            tracker.update(x, y, z, t)
            i += 1
        series.append((tick - first, tracker.rate_or_nan(tick)))
    out[POSE_METRIC] = series
    return out


def from_bag(path: Path) -> Series:
    import detector_eval
    out: Series = {}
    for t, m, v in detector_eval.load_bag(path):
        out.setdefault(m, []).append((t, v))
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("kind", choices=("bag", "records"))
    ap.add_argument("path", type=Path)
    ap.add_argument("--source", required=True, help="public description of the recording")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    raw = next(a.path.glob("*.db3")) if a.kind == "bag" else a.path
    digest = hashlib.sha256()
    with raw.open("rb") as fh:
        for block in iter(lambda: fh.read(1 << 20), b""):
            digest.update(block)
    series = from_bag(a.path) if a.kind == "bag" else from_records(a.path)
    times = [t for s in series.values() for t, _ in s]
    doc = {
        "source": a.source,
        "kind": "RECORDED-METRICS" if a.kind == "bag" else "RECONSTRUCTED-RATE",
        "raw_sha256": digest.hexdigest(),
        "duration_s": round(max(times) - min(times), 3),
        "n_samples": len(times),
        "series": {m: [[round(t, 6), None if not math.isfinite(v) else v] for t, v in s]
                   for m, s in sorted(series.items())},
    }
    a.out.write_text(json.dumps(doc, separators=(",", ":")) + "\n")
    print(f"{a.out}: {len(times)} samples, {len(series)} metrics, {doc['duration_s']} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
