#!/usr/bin/env python3
"""Tables from matrix.jsonl (markdown on stdout).

    python3 eval/gate/report.py eval/gate/results/matrix.jsonl.gz [--failures]
"""

import gzip
import json
import sys
from collections import defaultdict

from cases import CASES, END, ORDERS

ARMS = ("main", "lock", "gate")


def load(path):
    with (gzip.open(path, "rt") if path.endswith(".gz") else open(path)) as f:
        head, *rows = [json.loads(line) for line in f]
    return head, rows


def cell(rows, driver, never):
    """When the robot stood still (worst run), and whether it drove again although it should not have."""
    ran = [r[driver] for r in rows if driver in r]
    if not ran:
        return "no run" if rows else "-"
    if not never:
        return f"oldest command {max(r['max_age_s'] for r in ran):.2f} s"
    stuck = sum(r["never_stopped"] for r in ran)
    again = [sum(b - a for a, b in r["moves"][r["stop_s"] > 0:]) for r in ran]
    out = f"**never stops** ({stuck}/{len(ran)})" if stuck else f"{max(r['stop_s'] for r in ran):.2f} s"
    if any(again):
        out += f", **drives again** ({sum(x > 0 for x in again)}/{len(ran)}, up to {f'{max(again):.2f}' if max(again) >= 0.005 else 'under 0.01'} s)"
    return out


def main():
    head, rows = load(sys.argv[1])
    by = defaultdict(list)
    for r in rows:
        by[r["case"], r["arm"]].append(r)
    names = [n for n in [*CASES, *ORDERS] if any((n, a) in by for a in ARMS)]
    print(f"{len(rows)} runs, commit {head['commit']}, {head['repeat']} per cell of case, arm, middleware and transport.\n")
    print(f"Worst run of each cell: time from the stop request or the fault until the robot stands still, and motion after that. "
          f"Runs end {END} s after steady driving, so 'never' means until then.\n")
    print("| Case | " + " | ".join(f"{a}, {d}" for a in ARMS for d in ("hold", "deadman")) + " |")
    print("|---" * 7 + "|")
    for n in names:
        print(f"| {n} | " + " | ".join(cell(by[n, a], d, n in ORDERS or CASES[n]["expect"] == "never") for a in ARMS for d in ("hold", "deadman")) + " |")

    print("\nTime from the hazard to the last motion before standing still, `gate` arm, `hold` driver, seconds.\n")
    print("| Case | allowed | median | worst | oldest command acted on | release brought motion back |\n|---|---|---|---|---|---|")
    for n in names:
        spec = CASES.get(n)
        got = [r for r in by[n, "gate"] if "hold" in r]
        if not spec or not got:
            continue
        t = sorted(r["hold"]["stop_s"] for r in got)
        never = spec["expect"] == "never"
        rec = [r["recovery"]["ok"] for r in got if "recovery" in r]
        print(f"| {n} | {spec['by'] if never else '-'} | {t[len(t) // 2] if never else '-'} | {t[-1] if never else '-'} | "
              f"{max(r['hold']['max_age_s'] for r in got):.2f} | {f'{sum(rec)}/{len(rec)}' if rec else '-'} |")

    print("\nStops of the `gate` arm in cases where driving was allowed (false stops, unless the case explains them).\n")
    print("| Case | runs | latched | causes |\n|---|---|---|---|")
    for n in names:
        if n in ORDERS or CASES[n]["expect"] == "never" or not by[n, "gate"]:
            continue
        got = [[g[2] for g in r["gate"] if g[1] == "latched"] for r in by[n, "gate"] if "gate" in r]
        print(f"| {n} | {len(got)} | {sum(map(bool, got))} | {'; '.join(sorted({c for g in got for c in g})) or '-'} |")

    print("\nCost without a fault.\n\n| Arm | middleware | runs | driving, s | latched | longest stop in motion, s | "
          "latency p50 / p99 / max, ms | CPU gate / watcher / mux, % of a core |\n|---" + "|---" * 7 + "|")
    for a in ARMS:
        for key in sorted({(r["rmw"], r["transport"]) for r in rows}):
            got = [r for r in by["cruise, no fault", a] if (r["rmw"], r["transport"]) == key and "hold" in r]
            if not got:
                continue
            q = [max(r["latency_ms"][k] for r in got) for k in ("p50", "p99", "max") if all("latency_ms" in r for r in got)]
            p50 = sorted(r["latency_ms"]["p50"] for r in got if "latency_ms" in r)
            cpu = [max(r["cpu_pct"].get(p, 0) for r in got) for p in ("gate", "watch", "mux")]
            print(f"| {a} | {key[0]}, {key[1]} | {len(got)} | {len(got) * head['length_s']:.0f} | {sum(any(g[1] == 'latched' for g in r['gate']) for r in got)} | "
                  f"{max(r['hold']['longest_still_s'] for r in got)} | {p50[len(p50) // 2]} / {q[1]} / {q[2]} | {cpu[0]} / {cpu[1]} / {cpu[2]} |")

    errors = sum(len(r["setup_errors"]) for r in rows)
    print(f"\nSet-ups that never reached steady driving and were repeated: {errors}. Runs that never started: "
          f"{sum('hold' not in r for r in rows)}.")
    bad = [r for r in rows if r["arm"] == "gate" and not r["ok"] and CASES.get(r["case"], {"covered": True})["covered"]]
    print(f"\nFailed runs of the `gate` arm in covered cases: {len(bad)}.\n")
    for r in bad if len(bad) < 40 or "--failures" in sys.argv else bad[:40]:
        print("- " + json.dumps({k: v for k, v in r.items() if k not in ("ok", "repeat")}))


if __name__ == "__main__":
    main()
