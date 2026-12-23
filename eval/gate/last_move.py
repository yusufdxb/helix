#!/usr/bin/env python3
"""What did the GO2 hear after the last Move in the recorded trials of 2026-10-17? (recorded hardware)

    python3 eval/gate/last_move.py

Reads the event logs in hardware_eval_20261017/native_stop. The question is whether any of them shows the robot
without commands after a Move, which is the only way to see a timeout of the robot itself.
"""

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2] / "hardware_eval_20261017/native_stop"
print("| Trial | Moves | longest gap between Moves, s | last Move to first StopMove, s | StopMoves after it |\n|---|---|---|---|---|")
for f in sorted(ROOT.glob("*/evidence/evidence.json")):
    req = [e for e in json.loads(f.read_text())["events"] if e["kind"] == "req"]
    move = [e["t"] for e in req if e["api_id"] == 1008]
    if not move:
        continue
    stop = [e["t"] for e in req if e["api_id"] == 1003 and e["t"] > move[-1]]
    gap = max((b - a for a, b in zip(move, move[1:])), default=0.0)
    print(f"| {f.parts[-3]} | {len(move)} | {gap:.3f} | {stop[0] - move[-1]:.3f} | {len(stop)} |")
