36 runs, commit v0.3.0-wip-self-healing-184-gfcdcada, 3 per cell of case, arm, middleware and transport.

Worst run of each cell: time from the stop request or the fault until the robot stands still, and motion after that. Runs end 5.5 s after steady driving, so 'never' means until then.

| Case | main, hold | main, deadman | lock, hold | lock, deadman | gate, hold | gate, deadman |
|---|---|---|---|---|---|---|
| stop, second supervisor says no stop | 0.00 s | 0.00 s | **never stops** (6/6) | 0.49 s, **drives again** (5/6, up to 4.50 s) | 0.01 s | 0.01 s |
| stop, second supervisor says no stop, the first is killed | 0.00 s, **drives again** (6/6, up to 3.01 s) | 0.00 s, **drives again** (6/6, up to 3.01 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 4.40 s) | 0.01 s | 0.01 s |

Time from the hazard to the last motion before standing still, `gate` arm, `hold` driver, seconds.

| Case | allowed | median | worst | oldest command acted on | release brought motion back |
|---|---|---|---|---|---|
| stop, second supervisor says no stop | 0.35 | 0.003 | 0.006 | 0.04 | 6/6 |
| stop, second supervisor says no stop, the first is killed | 0.35 | 0.003 | 0.005 | 0.06 | 6/6 |

Stops of the `gate` arm in cases where driving was allowed (false stops, unless the case explains them).

| Case | runs | latched | causes |
|---|---|---|---|

Cost without a fault.

| Arm | middleware | runs | driving, s | latched | longest stop in motion, s | latency p50 / p99 / max, ms | CPU gate / watcher / mux, % of a core |
|---|---|---|---|---|---|---|---|

Set-ups that never reached steady driving and were repeated: 0. Runs that never started: 0.

Failed runs of the `gate` arm in covered cases: 0.

