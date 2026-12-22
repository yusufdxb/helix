#!/usr/bin/env python3
"""How often does a gate that is frozen at a random moment let an old command out when it wakes?

    python3 eval/gate/matrix.py --freeze-rate 1500 --out eval/gate/results/freeze_rate.json

Real processes. The gate gets SIGSTOP at a random moment of steady driving at 20 Hz and SIGCONT 0.35 s later, longer than its
limit of 0.3 s. Counted is every command that asks for motion and reaches the driver after the SIGCONT. Then navigation
goes to zero, the gate is released, and it drives again.
"""

import random
import signal
import tempfile
import time


def batch(matrix, rmw, n, seed):
    """[[commands that got out, time from the first of them to the stop], ...], one entry per freeze."""
    rng, out = random.Random(seed), []
    with tempfile.TemporaryDirectory(prefix="helixgate_") as tmp:
        s = matrix.Stack("gate", rmw, "udp", tmp)
        try:
            for p in s.parts:
                s.start(p)
            s.until(lambda: (s.tmp / "nav.log").exists() and (s.tmp / "sup.log").exists() and s.lines("M"), 30, "the first command")
            for _ in range(n):
                s.drive()
                time.sleep(0.2 + rng.random() * 0.1)
                s.signal("gate", signal.SIGSTOP)
                time.sleep(0.35)
                woke = matrix.now()
                s.signal("gate", signal.SIGCONT)
                s.until(lambda: s.gate_text().startswith("latched"), 5, "the latch")
                time.sleep(0.15)
                msgs = [(float(m[0]), float(m[1])) for m in s.lines("M")]
                old = [t for t, v in msgs if t > woke and v != 0]
                stop = [t for t, v in msgs if old and t >= old[0] and v == 0]
                out.append([len(old), round(stop[0] - old[0], 4) if stop else None])
        finally:
            s.close()
    return out


def summary(results):
    rows = [r for x in results for r in x["freezes"]]
    slips = [r for r in rows if r[0]]
    return {"freezes": len(rows), "let_something_out": len(slips), "most_commands_in_one": max((r[0] for r in rows), default=0),
            "longest_until_the_stop_s": max((r[1] for r in slips if r[1] is not None), default=None),
            "without_a_stop": sum(r[1] is None for r in slips)}
