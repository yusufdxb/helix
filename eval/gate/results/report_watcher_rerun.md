300 runs, commit v0.3.0-wip-self-healing-195-g065ad9e, 3 per cell of case, arm, middleware and transport.

Worst run of each cell: time from the stop request or the fault until the robot stands still, and motion after that. Runs end 5.5 s after steady driving, so 'never' means until then.

| Case | main, hold | main, deadman | lock, hold | lock, deadman | gate, hold | gate, deadman | sport, hold | sport, deadman |
|---|---|---|---|---|---|---|---|---|
| cruise, no fault | - | - | - | - | oldest command 0.17 s | oldest command 0.17 s | oldest command 0.13 s | oldest command 0.13 s |
| stop, no fault | - | - | - | - | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, supervisor, gate and watcher restarted, stop forgotten | - | - | - | - | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, watcher killed | - | - | - | - | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| cruise, watcher killed | - | - | - | - | 0.49 s | 0.49 s | 0.49 s | 0.49 s |
| cruise, watcher frozen 2 s | - | - | - | - | 0.48 s | 0.48 s | 0.52 s | 0.52 s |
| cruise, watcher frozen, gate dies meanwhile | - | - | - | - | 0.06 s | 0.00 s | 0.06 s | 0.00 s |
| cruise, gate, watcher and supervisor frozen | - | - | - | - | 0.01 s | 0.00 s | 0.02 s | 0.00 s |
| cruise, gate, watcher and supervisor frozen, nav and supervisor die meanwhile | - | - | - | - | 0.03 s | 0.00 s | 0.01 s | 0.00 s |
| stop, gate, watcher and supervisor frozen, supervisor dies meanwhile | - | - | - | - | 0.00 s | 0.00 s | 0.01 s | 0.01 s |
| cruise, watcher replaced after 0.25 s | - | - | - | - | 0.32 s | 0.32 s | 0.38 s | 0.38 s |
| stop, watcher replaced after 0.25 s | - | - | - | - | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| cruise, watcher killed, gate frozen, watcher restarted | - | - | - | - | 1.98 s | 0.00 s | 1.36 s | 0.00 s |
| cruise, watcher and gate killed, watcher restarted | - | - | - | - | 1.01 s | 0.00 s | 1.27 s | 0.00 s |
| NOT COVERED cruise, gate and watcher frozen together | - | - | - | - | 2.03 s | 0.50 s | 2.01 s | 0.50 s |
| NOT COVERED cruise, gate killed, watcher killed 0.17 s later | - | - | - | - | **never stops** (6/6) | 0.50 s | **never stops** (6/6) | 0.50 s |
| NOT COVERED cruise, the delay of the stop signal grows to 2 s, then a stop | - | - | - | - | 2.02 s | 2.02 s | 2.02 s | 2.02 s |
| NOT COVERED cruise, release while nav is frozen in motion, nav thaws | - | - | - | - | 0.32 s, **drives again** (6/6, up to 1.20 s) | 0.32 s, **drives again** (6/6, up to 1.20 s) | 0.31 s, **drives again** (6/6, up to 1.20 s) | 0.31 s, **drives again** (6/6, up to 1.20 s) |
| start-up, supervisor last | - | - | - | - | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, supervisor never | - | - | - | - | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, nav and mux first | - | - | - | - | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, gate last | - | - | - | - | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, watcher last | - | - | - | - | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, all at once | - | - | - | - | 0.00 s | 0.00 s | 0.00 s | 0.00 s |

## `gate`

Time from the fault or the stop request to the last motion, `hold` driver, seconds.

| Case | allowed | median | worst | oldest command acted on | release brought motion back | slips |
|---|---|---|---|---|---|---|
| cruise, no fault | - | - | - | 0.17 | - | 0 |
| stop, no fault | 0.35 | 0.002 | 0.005 | 0.06 | 9/9 | 0 |
| stop, supervisor, gate and watcher restarted, stop forgotten | 0.35 | 0.004 | 0.012 | 0.05 | 6/6 | 0 |
| stop, watcher killed | 0.35 | 0.005 | 0.005 | 0.06 | 6/6 | 0 |
| cruise, watcher killed | 0.75 | 0.481 | 0.491 | 0.11 | 6/6 | 0 |
| cruise, watcher frozen 2 s | 0.75 | 0.473 | 0.485 | 0.08 | 6/6 | 0 |
| cruise, watcher frozen, gate dies meanwhile | 0.55 | 0.06 | 0.061 | 2.01 | 6/6 | 0 |
| cruise, gate, watcher and supervisor frozen | 0.35 | 0.011 | 0.012 | 2.05 | 6/6 | 0 |
| cruise, gate, watcher and supervisor frozen, nav and supervisor die meanwhile | 0.35 | 0.006 | 0.028 | 2.08 | 6/6 | 0 |
| stop, gate, watcher and supervisor frozen, supervisor dies meanwhile | 0.35 | 0.004 | 0.004 | 0.05 | 6/6 | 0 |
| cruise, watcher replaced after 0.25 s | 0.75 | 0.314 | 0.317 | 0.06 | 6/6 | 0 |
| stop, watcher replaced after 0.25 s | 0.35 | 0.004 | 0.006 | 0.06 | 6/6 | 0 |
| cruise, watcher killed, gate frozen, watcher restarted | 1.75 | 1.013 | 1.981 | 2.53 | 5/6 | 0 |
| cruise, watcher and gate killed, watcher restarted | 1.75 | 1.011 | 1.013 | 1.56 | 6/6 | 0 |
| NOT COVERED cruise, gate and watcher frozen together | 0.55 | 2.011 | 2.028 | 2.04 | - | 0 |
| NOT COVERED cruise, gate killed, watcher killed 0.17 s later | 0.55 | 4.521 | 4.521 | 4.54 | - | 0 |
| NOT COVERED cruise, the delay of the stop signal grows to 2 s, then a stop | 0.35 | 2.017 | 2.019 | 0.18 | - | 0 |
| NOT COVERED cruise, release while nav is frozen in motion, nav thaws | 0.55 | 0.297 | 0.318 | 0.32 | - | 0 |

Slowest of 81 covered runs: 1.981 s (cruise, watcher killed, gate frozen, watcher restarted); 1.013 s (cruise, watcher and gate killed, watcher restarted); 0.491 s (cruise, watcher killed); 0.485 s (cruise, watcher frozen 2 s); 0.317 s (cruise, watcher replaced after 0.25 s); 0.061 s (cruise, watcher frozen, gate dies meanwhile).

Latches in cases where driving was allowed (false stops).

| Case | runs | latched | causes |
|---|---|---|---|
| cruise, no fault | 9 | 0 | - |

## `sport`

Time from the fault or the stop request to the last motion, `hold` driver, seconds.

| Case | allowed | median | worst | oldest command acted on | release brought motion back | slips |
|---|---|---|---|---|---|---|
| cruise, no fault | - | - | - | 0.13 | - | 0 |
| stop, no fault | 0.35 | 0.003 | 0.006 | 0.05 | 9/9 | 0 |
| stop, supervisor, gate and watcher restarted, stop forgotten | 0.35 | 0.004 | 0.005 | 0.05 | 6/6 | 0 |
| stop, watcher killed | 0.35 | 0.003 | 0.007 | 0.05 | 6/6 | 0 |
| cruise, watcher killed | 0.75 | 0.467 | 0.493 | 0.08 | 6/6 | 0 |
| cruise, watcher frozen 2 s | 0.75 | 0.502 | 0.518 | 0.06 | 6/6 | 0 |
| cruise, watcher frozen, gate dies meanwhile | 0.55 | 0.06 | 0.061 | 2.00 | 6/6 | 0 |
| cruise, gate, watcher and supervisor frozen | 0.35 | 0.012 | 0.018 | 2.04 | 6/6 | 0 |
| cruise, gate, watcher and supervisor frozen, nav and supervisor die meanwhile | 0.35 | 0.007 | 0.011 | 2.05 | 6/6 | 0 |
| stop, gate, watcher and supervisor frozen, supervisor dies meanwhile | 0.35 | 0.003 | 0.009 | 0.05 | 6/6 | 0 |
| cruise, watcher replaced after 0.25 s | 0.75 | 0.347 | 0.382 | 0.07 | 6/6 | 0 |
| stop, watcher replaced after 0.25 s | 0.35 | 0.007 | 0.011 | 0.05 | 6/6 | 0 |
| cruise, watcher killed, gate frozen, watcher restarted | 1.75 | 1.019 | 1.363 | 1.88 | 6/6 | 0 |
| cruise, watcher and gate killed, watcher restarted | 1.75 | 1.016 | 1.269 | 1.79 | 6/6 | 0 |
| NOT COVERED cruise, gate and watcher frozen together | 0.55 | 2.011 | 2.011 | 2.05 | - | 0 |
| NOT COVERED cruise, gate killed, watcher killed 0.17 s later | 0.55 | 4.521 | 4.521 | 4.55 | - | 0 |
| NOT COVERED cruise, the delay of the stop signal grows to 2 s, then a stop | 0.35 | 2.016 | 2.019 | 0.06 | - | 0 |
| NOT COVERED cruise, release while nav is frozen in motion, nav thaws | 0.55 | 0.308 | 0.311 | 0.31 | - | 0 |

Slowest of 81 covered runs: 1.363 s (cruise, watcher killed, gate frozen, watcher restarted); 1.269 s (cruise, watcher and gate killed, watcher restarted); 0.518 s (cruise, watcher frozen 2 s); 0.493 s (cruise, watcher killed); 0.382 s (cruise, watcher replaced after 0.25 s); 0.061 s (cruise, watcher frozen, gate dies meanwhile).

Latches in cases where driving was allowed (false stops).

| Case | runs | latched | causes |
|---|---|---|---|
| cruise, no fault | 9 | 0 | - |

Cost without a fault.

| Arm | middleware | runs | driving, s | latched | longest stop in motion, s | latency p50 / p99 / max, ms | CPU gate / watcher / mux, % of a core |
|---|---|---|---|---|---|---|---|
| gate | cyclone, udp | 3 | 16 | 0 | 0.0 | 3.78 / 4.52 / 5.43 | 0.54 / 0.36 / 0.54 |
| gate | fast, shm | 3 | 16 | 0 | 0.0 | 4.24 / 11.97 / 13.91 | 0.9 / 0.36 / 0.54 |
| gate | fast, udp | 3 | 16 | 0 | 0.0 | 4.64 / 64.77 / 78.73 | 0.72 / 0.18 / 0.36 |
| sport | cyclone, udp | 3 | 16 | 0 | 0.0 | 0.34 / 1.34 / 3.6 | 0.9 / 0.36 / 0.55 |
| sport | fast, shm | 3 | 16 | 0 | 0.0 | 1.17 / 28.07 / 43.17 | 1.09 / 0.54 / 0.36 |
| sport | fast, udp | 3 | 16 | 0 | 0.0 | 0.9 / 7.02 / 10.0 | 0.9 / 0.18 / 0.36 |

Set-ups that never reached steady driving and were repeated: 0. Runs that never started: 0.

Gate runs in covered cases: 252, failed: 1.

- {"case": "cruise, watcher killed, gate frozen, watcher restarted", "arm": "gate", "rmw": "fast", "transport": "udp", "load1": 24.3, "refused_at_start": [], "hold": {"ok": false, "stop_s": 1.981, "never_stopped": false, "slips": 0, "after_quiet": 0, "unintended_n": 1, "unintended_s": 0.231, "max_age_s": 2.531, "longest_still_s": 1.938, "moves": [[1.6, 3.581]]}, "deadman": {"ok": true, "stop_s": 0.0, "never_stopped": false, "slips": 0, "after_quiet": 0, "unintended_n": 0, "unintended_s": 0, "max_age_s": 0.0, "longest_still_s": 3.919, "moves": []}, "gap_nav_sent_s": 0.086, "gap_driver_got_s": 2.529, "other_requests": 0, "driver_paused_s": 0.0, "gate": [], "recovery": {"latched": false, "motion_before_release": false, "release_while_commanded": "", "released": false, "ok": false}, "setup_errors": []}
