#!/usr/bin/env python3
"""Tables from matrix.jsonl (markdown on stdout).

    python3 eval/gate/report.py eval/gate/results/matrix.jsonl.gz [--failures]
"""

import gzip
import json
import sys
from collections import defaultdict

from cases import CASES, END, ORDERS

ARMS = ("main", "lock", "gate", "sport")
GATES = ("gate", "sport")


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


def details(arm, names, by):
    print(f"\n## `{arm}`\n\nTime from the fault or the stop request to the last motion, `hold` driver, seconds.\n")
    print("| Case | allowed | median | worst | oldest command acted on | release brought motion back | slips |\n|---|---|---|---|---|---|---|")
    worst = []
    for n in names:
        spec = CASES.get(n)
        got = [r for r in by[n, arm] if "hold" in r]
        if not spec or not got:
            continue
        t = sorted(r["hold"]["stop_s"] for r in got)
        never = spec["expect"] == "never"
        if never and spec["covered"]:
            worst += [(x, n) for x in t]
        rec = [r["recovery"]["ok"] for r in got if "recovery" in r]
        print(f"| {n} | {spec['by'] if never else '-'} | {t[len(t) // 2] if never else '-'} | {t[-1] if never else '-'} | "
              f"{max(r['hold']['max_age_s'] for r in got):.2f} | {f'{sum(rec)}/{len(rec)}' if rec else '-'} | {sum(r['hold']['slips'] for r in got)} |")
    worst.sort(reverse=True)
    if worst:
        seen = dict((n, x) for x, n in reversed(worst))
        print(f"\nSlowest of {len(worst)} covered runs: " + "; ".join(f"{x:.3f} s ({n})" for n, x in sorted(seen.items(), key=lambda i: -i[1])[:6]) + ".")
    print("\nLatches in cases where driving was allowed (false stops).\n\n| Case | runs | latched | causes |\n|---|---|---|---|")
    for n in names:
        if n in ORDERS or CASES[n]["expect"] == "never" or not by[n, arm]:
            continue
        got = [[g[2] for g in r["gate"] if g[1] == "latched"] for r in by[n, arm] if "gate" in r]
        print(f"| {n} | {len(got)} | {sum(map(bool, got))} | {'; '.join(sorted({c for g in got for c in g})) or '-'} |")


def pair_report(rows):
    ran = [r for r in rows if "hold" in r]
    print(f"Two faults at once, `gate`: {sum(r['ok'] for r in rows)} of {len(rows)} runs met the criterion, {len({r['case'] for r in rows})} different "
          f"pairs, orders and gaps. Slips: {sum(r['hold']['slips'] for r in ran)}.\n")
    t = sorted(((r["hold"]["stop_s"], r["case"], r["rmw"]) for r in ran), reverse=True)
    print("Time from the first fault to the last motion, `hold` driver, seconds.\n\n| | runs | median | worst |\n|---|---|---|---|")
    both = [x for x in t if "gate " in x[1] and "watch " in x[1]]
    away = [x for x in t if "driver " in x[1]]
    rest = [x for x in t if x not in both and x not in away]
    for name, g in (("gate and watcher both down", both), ("driver away", away), ("all other pairs", rest)):
        if g:
            print(f"| {name} | {len(g)} | {g[len(g) // 2][0]} | {g[0][0]} ({g[0][1]}, {g[0][2]}) |")


def main():
    head, rows = load(sys.argv[1])
    if rows and all(r["case"].startswith("pair, ") for r in rows):
        print(f"{len(rows)} runs, commit {head['commit']}.\n")
        pair_report(rows)
        return failures(rows, lambda r: True)
    by = defaultdict(list)
    for r in rows:
        by[r["case"], r["arm"]].append(r)
    names = [n for n in [*CASES, *ORDERS] if any((n, a) in by for a in ARMS)]
    print(f"{len(rows)} runs, commit {head['commit']}, {head['repeat']} per cell of case, arm, middleware and transport.\n")
    print(f"Worst run of each cell: time from the stop request or the fault until the robot stands still, and motion after that. "
          f"Runs end {END} s after steady driving, so 'never' means until then.\n")
    print("| Case | " + " | ".join(f"{a}, {d}" for a in ARMS for d in ("hold", "deadman")) + " |")
    print("|---" * (1 + 2 * len(ARMS)) + "|")
    for n in names:
        print(f"| {n} | " + " | ".join(cell(by[n, a], d, n in ORDERS or CASES[n]["expect"] == "never") for a in ARMS for d in ("hold", "deadman")) + " |")

    for arm in GATES:
        details(arm, names, by)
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

    failures(rows, lambda r: r["arm"] in GATES and CASES.get(r["case"], {"covered": True})["covered"])


def failures(rows, counted):
    late = sorted(r["driver_connected_after_s"] for r in rows if "driver_connected_after_s" in r and r["arm"] in GATES)
    if late:
        print(f"\nWith the gate, a restarted driver heard its first message after {late[len(late) // 2]} s (median), {late[-1]} s (worst of {len(late)}). "
              "Until then nothing can stop it, or a robot that keeps its last command.")
    print(f"\nSet-ups that never reached steady driving and were repeated: {sum(len(r['setup_errors']) for r in rows)}. Runs that never started: "
          f"{sum('hold' not in r for r in rows)}.")
    mine = [r for r in rows if counted(r)]
    bad = [r for r in mine if not r["ok"]]
    print(f"\nGate runs in covered cases: {len(mine)}, failed: {len(bad)}.\n")
    for r in bad if len(bad) < 40 or "--failures" in sys.argv else bad[:40]:
        print("- " + json.dumps({k: v for k, v in r.items() if k not in ("ok", "repeat")}))


if __name__ == "__main__":
    main()
