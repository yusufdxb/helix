1704 runs, commit v0.3.0-wip-self-healing-187-g39ce68b, 3 per cell of case, arm, middleware and transport.

Worst run of each cell: time from the stop request or the fault until the robot stands still, and motion after that. Runs end 5.5 s after steady driving, so 'never' means until then.

| Case | main, hold | main, deadman | lock, hold | lock, deadman | gate, hold | gate, deadman | sport, hold | sport, deadman |
|---|---|---|---|---|---|---|---|---|
| cruise, no fault | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.08 s | oldest command 0.08 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s |
| stop, no fault | 0.01 s | 0.01 s | **never stops** (9/9) | 0.48 s | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, supervisor killed | 0.00 s, **drives again** (6/6, up to 4.05 s) | 0.00 s, **drives again** (6/6, up to 4.05 s) | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, supervisor restarted, forgot the stop | 0.00 s, **drives again** (6/6, up to 4.00 s) | 0.00 s, **drives again** (6/6, up to 4.00 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.49 s) | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, supervisor frozen 2 s, then clears the stop | 0.00 s, **drives again** (6/6, up to 4.05 s) | 0.00 s, **drives again** (6/6, up to 4.05 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.50 s) | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, second supervisor says no stop | 0.00 s | 0.00 s | **never stops** (6/6) | 0.49 s, **drives again** (6/6, up to 4.50 s) | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, second supervisor says no stop, the first is killed | 0.00 s, **drives again** (6/6, up to 3.05 s) | 0.00 s, **drives again** (6/6, up to 3.05 s) | **never stops** (6/6) | 0.49 s, **drives again** (6/6, up to 4.50 s) | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, supervisor killed, clock 30 s back | 0.00 s, **drives again** (6/6, up to 4.01 s) | 0.00 s, **drives again** (6/6, up to 0.95 s) | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, supervisor goes inactive | 0.00 s, **drives again** (6/6, up to 4.01 s) | 0.00 s, **drives again** (6/6, up to 4.01 s) | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, stop signal lost on the way | 0.00 s, **drives again** (6/6, up to 4.01 s) | 0.00 s, **drives again** (6/6, up to 4.01 s) | **never stops** (6/6) | 0.48 s | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, supervisor and gate restarted, stop forgotten | - | - | - | - | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, supervisor, gate and watcher restarted, stop forgotten | - | - | - | - | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, mux restarted | 0.00 s, **drives again** (2/6, up to 0.05 s) | 0.00 s, **drives again** (2/6, up to 0.05 s) | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, mux frozen 2 s | 0.00 s | 0.00 s | **never stops** (6/6) | 0.47 s | 0.00 s | 0.00 s | 0.01 s | 0.01 s |
| stop, nav restarted | 0.00 s | 0.00 s | **never stops** (6/6) | 0.47 s | 0.00 s | 0.00 s | 0.01 s | 0.01 s |
| stop, driver restarted | 0.00 s | 0.00 s | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, gate restarted | - | - | - | - | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, gate frozen 2 s | - | - | - | - | 0.00 s | 0.00 s | 0.01 s | 0.01 s |
| stop, watcher killed | - | - | - | - | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, clock 30 s back | 0.00 s | 0.00 s | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, clock 30 s forward | 0.00 s, **drives again** (3/6, up to under 0.01 s) | 0.00 s, **drives again** (3/6, up to under 0.01 s) | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| stop, clock back six times | 0.00 s | 0.00 s | **never stops** (9/9) | 0.47 s | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| cruise, goal reached, silence, next goal | oldest command 0.10 s | oldest command 0.10 s | oldest command 0.10 s | oldest command 0.10 s | oldest command 0.15 s | oldest command 0.15 s | oldest command 0.06 s | oldest command 0.06 s |
| cruise, nav killed | **never stops** (6/6) | 0.50 s | **never stops** (6/6) | 0.47 s | 0.31 s | 0.31 s | 0.31 s | 0.31 s |
| cruise, nav frozen 2 s | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.50 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.50 s) | 0.31 s | 0.31 s | 0.31 s | 0.31 s |
| cruise, nav restarted | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.49 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.49 s) | 0.31 s | 0.31 s | 0.31 s | 0.31 s |
| cruise, mux killed | **never stops** (6/6) | 0.50 s | **never stops** (6/6) | 0.50 s | 0.31 s | 0.31 s | 0.30 s | 0.30 s |
| cruise, mux killed, then a stop | **never stops** (6/6) | 0.47 s | **never stops** (6/6) | 0.47 s | 0.30 s | 0.30 s | 0.30 s | 0.30 s |
| cruise, mux restarted | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.44 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.44 s) | 0.31 s | 0.31 s | 0.30 s | 0.30 s |
| cruise, mux frozen 2 s | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.50 s) | **never stops** (6/6) | 0.50 s, **drives again** (6/6, up to 2.51 s) | 0.31 s | 0.31 s | 0.30 s | 0.30 s |
| cruise, second mux | - | - | - | - | 0.15 s | 0.15 s | 0.18 s | 0.18 s |
| cruise, nav killed, 50 old commands at once | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 0.50 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 0.50 s) | 0.31 s | 0.31 s | 0.31 s | 0.31 s |
| cruise, supervisor killed | **never stops** (6/6) | **never stops** (6/6) | **never stops** (6/6) | 1.01 s | 0.51 s | 0.51 s | 0.51 s | 0.51 s |
| cruise, supervisor frozen 2 s | **never stops** (6/6) | **never stops** (6/6) | **never stops** (6/6) | 0.93 s, **drives again** (6/6, up to 2.50 s) | 0.48 s | 0.48 s | 0.51 s | 0.51 s |
| cruise, supervisor restarted | **never stops** (6/6) | **never stops** (6/6) | **never stops** (6/6) | 1.00 s, **drives again** (6/6, up to 2.49 s) | 0.51 s | 0.51 s | 0.51 s | 0.51 s |
| cruise, supervisor goes inactive | **never stops** (6/6) | **never stops** (6/6) | **never stops** (6/6) | 0.97 s | 0.49 s | 0.49 s | 0.50 s | 0.50 s |
| cruise, supervisor inactive 2 s | **never stops** (6/6) | **never stops** (6/6) | **never stops** (6/6) | 0.95 s, **drives again** (6/6, up to 2.50 s) | 0.49 s | 0.49 s | 0.53 s | 0.53 s |
| cruise, commands kept back 2 s, then delivered | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.51 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.51 s) | 0.31 s | 0.31 s | 0.31 s | 0.31 s |
| cruise, commands kept back, nav killed, then delivered | **never stops** (6/6) | 0.51 s, **drives again** (6/6, up to 0.50 s) | **never stops** (6/6) | 0.51 s, **drives again** (6/6, up to 0.50 s) | 0.30 s | 0.30 s | 0.30 s | 0.30 s |
| cruise, stop signal kept back 2 s, a stop meanwhile | 2.01 s | 2.01 s | **never stops** (6/6) | 0.97 s | 0.51 s | 0.51 s | 0.47 s | 0.47 s |
| cruise, a recorder subscribes | - | - | - | - | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s |
| cruise, gate killed | - | - | - | - | 0.31 s | 0.31 s | 0.31 s | 0.31 s |
| cruise, gate frozen 2 s | - | - | - | - | 0.30 s | 0.30 s | 0.31 s | 0.31 s |
| cruise, gate restarted | - | - | - | - | 0.31 s | 0.31 s | 0.31 s | 0.31 s |
| cruise, second gate | - | - | - | - | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.06 s |
| cruise, watcher killed | - | - | - | - | 0.50 s | 0.50 s | 0.49 s | 0.49 s |
| cruise, watcher frozen 2 s | - | - | - | - | 0.50 s | 0.50 s | 0.51 s | 0.51 s |
| cruise, mux frozen, nav dies meanwhile | **never stops** (6/6) | 0.50 s, **drives again** (6/6, up to 0.50 s) | **never stops** (6/6) | 0.50 s, **drives again** (1/6, up to 0.50 s) | 0.31 s | 0.31 s | 0.30 s | 0.30 s |
| cruise, driver frozen, nav dies meanwhile | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 0.50 s) | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 0.50 s) | 0.01 s | 0.00 s, **drives again** (3/6, up to under 0.01 s) | 0.01 s | 0.00 s, **drives again** (1/6, up to under 0.01 s) |
| cruise, gate frozen, nav and supervisor die meanwhile | - | - | - | - | 0.31 s | 0.31 s | 0.30 s | 0.30 s |
| cruise, watcher frozen, gate dies meanwhile | - | - | - | - | 0.06 s | 0.00 s | 0.06 s | 0.00 s |
| cruise, gate, watcher and supervisor frozen | - | - | - | - | 0.01 s | 0.00 s | 0.01 s | 0.00 s |
| cruise, gate, watcher and supervisor frozen, nav and supervisor die meanwhile | - | - | - | - | 0.01 s | 0.00 s | 0.01 s | 0.00 s |
| stop, gate, watcher and supervisor frozen, supervisor dies meanwhile | - | - | - | - | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| cruise, driver restarted | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 2.49 s) | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 2.49 s) | 0.04 s | 0.00 s | 0.06 s | 0.00 s |
| cruise, gate killed, another gate runs | - | - | - | - | 0.32 s | 0.32 s | 0.31 s | 0.31 s |
| stop, release asked while a mux with a wrong clock commands motion | - | - | - | - | 0.01 s | 0.01 s | 0.01 s | 0.01 s |
| cruise, watcher killed, gate frozen, watcher restarted | - | - | - | - | 3.01 s | 0.00 s | 1.02 s | 0.00 s |
| cruise, watcher and gate killed, watcher restarted | - | - | - | - | 1.02 s | 0.00 s | 1.02 s | 0.00 s |
| cruise, supervisor and mux clocks 30 ms ahead | oldest command 0.08 s | oldest command 0.08 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.05 s | oldest command 0.05 s | oldest command 0.08 s | oldest command 0.08 s |
| cruise, supervisor and mux clocks 0.2 s behind | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.09 s | oldest command 0.09 s | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.06 s |
| cruise, supervisor dies, its last signal comes 0.4 s late | - | - | **never stops** (6/6) | 1.42 s | 0.96 s | 0.96 s | 0.96 s | 0.96 s |
| cruise, nav dies, its last command comes 0.25 s late | **never stops** (6/6) | 0.75 s | **never stops** (6/6) | 0.75 s | 0.56 s | 0.56 s | 0.56 s | 0.56 s |
| cruise, clock 30 s back | oldest command 0.08 s | oldest command 0.08 s | oldest command 0.26 s | oldest command 0.26 s | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.10 s | oldest command 0.10 s |
| cruise, clock 30 s forward | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.10 s | oldest command 0.10 s | oldest command 0.16 s | oldest command 0.16 s | oldest command 0.15 s | oldest command 0.15 s |
| cruise, clock back six times | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.09 s | oldest command 0.09 s |
| cruise, starved CPU 2 s | oldest command 0.17 s | oldest command 0.17 s | oldest command 0.16 s | oldest command 0.16 s | oldest command 0.14 s | oldest command 0.14 s | oldest command 0.14 s | oldest command 0.14 s |
| starved CPU, then a stop | 0.01 s | 0.01 s | **never stops** (6/6) | 0.52 s | 0.02 s | 0.02 s | 0.03 s | 0.03 s |
| cruise, 200 ms stalls of everything for 2 s | oldest command 0.26 s | oldest command 0.26 s | oldest command 0.27 s | oldest command 0.27 s | oldest command 0.26 s | oldest command 0.26 s | oldest command 0.25 s | oldest command 0.25 s |
| cruise, everything frozen 1 s | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 3.51 s) | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 3.46 s) | 0.01 s | 0.00 s, **drives again** (1/6, up to under 0.01 s) | 0.01 s | 0.00 s |
| driver frozen 2 s, a stop meanwhile | 0.01 s | 0.00 s, **drives again** (1/6, up to under 0.01 s) | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 0.50 s) | 0.01 s | 0.00 s, **drives again** (2/6, up to under 0.01 s) | 0.01 s | 0.00 s, **drives again** (1/6, up to under 0.01 s) |
| NOT COVERED cruise, gate and watcher frozen together | - | - | - | - | 2.01 s | 0.50 s | 2.02 s | 0.50 s |
| NOT COVERED cruise, nothing reaches the driver for 2 s | - | - | - | - | **never stops** (6/6) | 0.51 s | - | - |
| NOT COVERED cruise, driver killed | **never stops** (6/6) | 0.50 s | **never stops** (6/6) | 0.50 s | **never stops** (6/6) | 0.50 s | **never stops** (6/6) | 0.50 s |
| NOT COVERED cruise, nav killed, old commands repeated at 20 Hz | **never stops** (6/6) | 0.51 s, **drives again** (6/6, up to 3.40 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 3.40 s) | 0.32 s | 0.32 s | 0.31 s | 0.31 s |
| start-up, supervisor last | 0.00 s, **drives again** (6/6, up to 5.22 s) | 0.00 s, **drives again** (6/6, up to 5.22 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, supervisor never | 0.00 s, **drives again** (6/6, up to 4.62 s) | 0.00 s, **drives again** (6/6, up to 4.62 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, nav and mux first | 0.00 s, **drives again** (6/6, up to 4.59 s) | 0.00 s, **drives again** (6/6, up to 4.59 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, gate last | 0.00 s, **drives again** (6/6, up to 4.58 s) | 0.00 s, **drives again** (6/6, up to 4.58 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, watcher last | 0.00 s, **drives again** (6/6, up to 4.58 s) | 0.00 s, **drives again** (6/6, up to 4.58 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, all at once | 0.00 s, **drives again** (6/6, up to 4.01 s) | 0.00 s, **drives again** (6/6, up to 4.01 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s | 0.00 s |

## `gate`

Time from the fault or the stop request to the last motion, `hold` driver, seconds.

| Case | allowed | median | worst | oldest command acted on | release brought motion back | slips |
|---|---|---|---|---|---|---|
| cruise, no fault | - | - | - | 0.07 | - | 0 |
| stop, no fault | 0.35 | 0.004 | 0.005 | 0.05 | 9/9 | 0 |
| stop, supervisor killed | 0.35 | 0.006 | 0.006 | 0.05 | 6/6 | 0 |
| stop, supervisor restarted, forgot the stop | 0.35 | 0.004 | 0.005 | 0.06 | 6/6 | 0 |
| stop, supervisor frozen 2 s, then clears the stop | 0.35 | 0.005 | 0.006 | 0.06 | 6/6 | 0 |
| stop, second supervisor says no stop | 0.35 | 0.004 | 0.007 | 0.06 | 6/6 | 0 |
| stop, second supervisor says no stop, the first is killed | 0.35 | 0.006 | 0.007 | 0.05 | 6/6 | 0 |
| stop, supervisor killed, clock 30 s back | 0.35 | 0.004 | 0.009 | 0.06 | 6/6 | 0 |
| stop, supervisor goes inactive | 0.35 | 0.007 | 0.008 | 0.05 | 6/6 | 0 |
| stop, stop signal lost on the way | 0.35 | 0.006 | 0.011 | 0.06 | 6/6 | 0 |
| stop, supervisor and gate restarted, stop forgotten | 0.35 | 0.003 | 0.006 | 0.06 | 6/6 | 0 |
| stop, supervisor, gate and watcher restarted, stop forgotten | 0.35 | 0.002 | 0.007 | 0.06 | 6/6 | 0 |
| stop, mux restarted | 0.35 | 0.005 | 0.011 | 0.07 | 6/6 | 0 |
| stop, mux frozen 2 s | 0.35 | 0.003 | 0.004 | 0.05 | 6/6 | 0 |
| stop, nav restarted | 0.35 | 0.003 | 0.004 | 0.06 | 6/6 | 0 |
| stop, driver restarted | 0.35 | 0.007 | 0.01 | 0.06 | 6/6 | 0 |
| stop, gate restarted | 0.35 | 0.003 | 0.006 | 0.06 | 6/6 | 0 |
| stop, gate frozen 2 s | 0.35 | 0.003 | 0.004 | 0.05 | 6/6 | 0 |
| stop, watcher killed | 0.35 | 0.005 | 0.006 | 0.06 | 6/6 | 0 |
| stop, clock 30 s back | 0.35 | 0.004 | 0.006 | 0.05 | 6/6 | 0 |
| stop, clock 30 s forward | 0.35 | 0.005 | 0.007 | 0.05 | 6/6 | 0 |
| stop, clock back six times | 0.35 | 0.003 | 0.014 | 0.06 | 9/9 | 0 |
| cruise, goal reached, silence, next goal | - | - | - | 0.15 | - | 0 |
| cruise, nav killed | 0.55 | 0.299 | 0.307 | 0.31 | 6/6 | 0 |
| cruise, nav frozen 2 s | 0.55 | 0.297 | 0.307 | 0.31 | 6/6 | 0 |
| cruise, nav restarted | 0.55 | 0.299 | 0.311 | 0.31 | 6/6 | 0 |
| cruise, mux killed | 0.55 | 0.298 | 0.306 | 0.31 | 6/6 | 0 |
| cruise, mux killed, then a stop | 0.55 | 0.298 | 0.301 | 0.31 | 6/6 | 0 |
| cruise, mux restarted | 0.55 | 0.299 | 0.307 | 0.32 | 6/6 | 0 |
| cruise, mux frozen 2 s | 0.55 | 0.3 | 0.31 | 0.31 | 6/6 | 0 |
| cruise, second mux | 2.5 | 0.083 | 0.153 | 0.06 | 6/6 | 0 |
| cruise, nav killed, 50 old commands at once | 0.55 | 0.292 | 0.307 | 0.31 | 6/6 | 0 |
| cruise, supervisor killed | 0.75 | 0.46 | 0.506 | 0.06 | 6/6 | 0 |
| cruise, supervisor frozen 2 s | 0.75 | 0.454 | 0.482 | 0.07 | 6/6 | 0 |
| cruise, supervisor restarted | 0.75 | 0.497 | 0.505 | 0.06 | 6/6 | 0 |
| cruise, supervisor goes inactive | 0.75 | 0.458 | 0.493 | 0.06 | 6/6 | 0 |
| cruise, supervisor inactive 2 s | 0.75 | 0.461 | 0.492 | 0.06 | 6/6 | 0 |
| cruise, commands kept back 2 s, then delivered | 0.55 | 0.296 | 0.307 | 0.31 | 6/6 | 0 |
| cruise, commands kept back, nav killed, then delivered | 0.55 | 0.283 | 0.298 | 0.31 | 6/6 | 0 |
| cruise, stop signal kept back 2 s, a stop meanwhile | 0.75 | 0.503 | 0.514 | 0.06 | 6/6 | 0 |
| cruise, a recorder subscribes | - | - | - | 0.07 | - | 0 |
| cruise, gate killed | 0.55 | 0.294 | 0.309 | 0.33 | 6/6 | 0 |
| cruise, gate frozen 2 s | 0.55 | 0.294 | 0.303 | 0.35 | 6/6 | 0 |
| cruise, gate restarted | 0.55 | 0.305 | 0.309 | 0.35 | 6/6 | 0 |
| cruise, second gate | - | - | - | 0.06 | - | 0 |
| cruise, watcher killed | 0.75 | 0.49 | 0.498 | 0.06 | 6/6 | 0 |
| cruise, watcher frozen 2 s | 0.75 | 0.489 | 0.496 | 0.06 | 6/6 | 0 |
| cruise, mux frozen, nav dies meanwhile | 0.55 | 0.3 | 0.307 | 0.31 | 6/6 | 0 |
| cruise, driver frozen, nav dies meanwhile | 0.35 | 0.01 | 0.012 | 2.06 | 6/6 | 0 |
| cruise, gate frozen, nav and supervisor die meanwhile | 0.55 | 0.301 | 0.312 | 0.34 | 6/6 | 0 |
| cruise, watcher frozen, gate dies meanwhile | 0.55 | 0.06 | 0.061 | 2.01 | 6/6 | 0 |
| cruise, gate, watcher and supervisor frozen | 0.35 | 0.012 | 0.013 | 2.06 | 6/6 | 0 |
| cruise, gate, watcher and supervisor frozen, nav and supervisor die meanwhile | 0.35 | 0.006 | 0.007 | 2.05 | 6/6 | 0 |
| stop, gate, watcher and supervisor frozen, supervisor dies meanwhile | 0.35 | 0.005 | 0.006 | 0.05 | 6/6 | 0 |
| cruise, driver restarted | 1.0 | 0.022 | 0.036 | 2.07 | 6/6 | 0 |
| cruise, gate killed, another gate runs | 0.55 | 0.295 | 0.318 | 0.33 | 6/6 | 0 |
| stop, release asked while a mux with a wrong clock commands motion | 0.35 | 0.005 | 0.006 | 0.02 | 6/6 | 0 |
| cruise, watcher killed, gate frozen, watcher restarted | 1.75 | 1.016 | 3.011 | 3.56 | 6/6 | 0 |
| cruise, watcher and gate killed, watcher restarted | 1.75 | 1.012 | 1.017 | 1.56 | 6/6 | 0 |
| cruise, supervisor and mux clocks 30 ms ahead | - | - | - | 0.05 | - | 0 |
| cruise, supervisor and mux clocks 0.2 s behind | - | - | - | 0.06 | - | 0 |
| cruise, supervisor dies, its last signal comes 0.4 s late | 1.25 | 0.45 | 0.961 | 0.07 | 6/6 | 0 |
| cruise, nav dies, its last command comes 0.25 s late | 0.85 | 0.559 | 0.562 | 0.55 | 6/6 | 0 |
| cruise, clock 30 s back | - | - | - | 0.06 | - | 0 |
| cruise, clock 30 s forward | - | - | - | 0.16 | - | 0 |
| cruise, clock back six times | - | - | - | 0.07 | - | 0 |
| cruise, starved CPU 2 s | - | - | - | 0.14 | - | 0 |
| starved CPU, then a stop | 1.0 | 0.018 | 0.021 | 0.06 | 6/6 | 0 |
| cruise, 200 ms stalls of everything for 2 s | - | - | - | 0.26 | - | 0 |
| cruise, everything frozen 1 s | 0.35 | 0.007 | 0.007 | 1.06 | 6/6 | 0 |
| driver frozen 2 s, a stop meanwhile | 0.35 | 0.008 | 0.009 | 2.06 | 6/6 | 0 |
| NOT COVERED cruise, gate and watcher frozen together | 0.55 | 2.01 | 2.012 | 2.05 | - | 0 |
| NOT COVERED cruise, nothing reaches the driver for 2 s | 0.75 | 4.512 | 4.513 | 4.55 | - | 0 |
| NOT COVERED cruise, driver killed | 0.55 | 4.522 | 4.524 | 4.56 | - | 0 |
| NOT COVERED cruise, nav killed, old commands repeated at 20 Hz | 0.55 | 0.307 | 0.316 | 0.31 | - | 0 |

Slowest of 366 covered runs: 3.011 s (cruise, watcher killed, gate frozen, watcher restarted); 1.017 s (cruise, watcher and gate killed, watcher restarted); 0.961 s (cruise, supervisor dies, its last signal comes 0.4 s late); 0.562 s (cruise, nav dies, its last command comes 0.25 s late); 0.514 s (cruise, stop signal kept back 2 s, a stop meanwhile); 0.506 s (cruise, supervisor killed).

Latches in cases where driving was allowed (false stops).

| Case | runs | latched | causes |
|---|---|---|---|
| cruise, no fault | 9 | 0 | - |
| cruise, goal reached, silence, next goal | 6 | 0 | - |
| cruise, a recorder subscribes | 6 | 0 | - |
| cruise, second gate | 6 | 0 | - |
| cruise, supervisor and mux clocks 30 ms ahead | 6 | 0 | - |
| cruise, supervisor and mux clocks 0.2 s behind | 6 | 0 | - |
| cruise, clock 30 s back | 9 | 0 | - |
| cruise, clock 30 s forward | 6 | 0 | - |
| cruise, clock back six times | 9 | 0 | - |
| cruise, starved CPU 2 s | 6 | 0 | - |
| cruise, 200 ms stalls of everything for 2 s | 6 | 0 | - |

## `sport`

Time from the fault or the stop request to the last motion, `hold` driver, seconds.

| Case | allowed | median | worst | oldest command acted on | release brought motion back | slips |
|---|---|---|---|---|---|---|
| cruise, no fault | - | - | - | 0.07 | - | 0 |
| stop, no fault | 0.35 | 0.004 | 0.006 | 0.05 | 9/9 | 0 |
| stop, supervisor killed | 0.35 | 0.005 | 0.009 | 0.04 | 6/6 | 0 |
| stop, supervisor restarted, forgot the stop | 0.35 | 0.004 | 0.005 | 0.05 | 6/6 | 0 |
| stop, supervisor frozen 2 s, then clears the stop | 0.35 | 0.004 | 0.011 | 0.05 | 6/6 | 0 |
| stop, second supervisor says no stop | 0.35 | 0.004 | 0.006 | 0.05 | 6/6 | 0 |
| stop, second supervisor says no stop, the first is killed | 0.35 | 0.005 | 0.007 | 0.05 | 6/6 | 0 |
| stop, supervisor killed, clock 30 s back | 0.35 | 0.005 | 0.006 | 0.05 | 6/6 | 0 |
| stop, supervisor goes inactive | 0.35 | 0.005 | 0.006 | 0.03 | 6/6 | 0 |
| stop, stop signal lost on the way | 0.35 | 0.006 | 0.007 | 0.05 | 6/6 | 0 |
| stop, supervisor and gate restarted, stop forgotten | 0.35 | 0.004 | 0.005 | 0.05 | 6/6 | 0 |
| stop, supervisor, gate and watcher restarted, stop forgotten | 0.35 | 0.003 | 0.006 | 0.04 | 6/6 | 0 |
| stop, mux restarted | 0.35 | 0.004 | 0.005 | 0.05 | 6/6 | 0 |
| stop, mux frozen 2 s | 0.35 | 0.004 | 0.007 | 0.05 | 6/6 | 0 |
| stop, nav restarted | 0.35 | 0.003 | 0.006 | 0.02 | 6/6 | 0 |
| stop, driver restarted | 0.35 | 0.005 | 0.005 | 0.04 | 6/6 | 0 |
| stop, gate restarted | 0.35 | 0.005 | 0.007 | 0.05 | 6/6 | 0 |
| stop, gate frozen 2 s | 0.35 | 0.003 | 0.005 | 0.05 | 6/6 | 0 |
| stop, watcher killed | 0.35 | 0.005 | 0.005 | 0.05 | 6/6 | 0 |
| stop, clock 30 s back | 0.35 | 0.004 | 0.006 | 0.05 | 6/6 | 0 |
| stop, clock 30 s forward | 0.35 | 0.004 | 0.005 | 0.05 | 6/6 | 0 |
| stop, clock back six times | 0.35 | 0.003 | 0.005 | 0.05 | 9/9 | 0 |
| cruise, goal reached, silence, next goal | - | - | - | 0.06 | - | 0 |
| cruise, nav killed | 0.55 | 0.305 | 0.309 | 0.31 | 6/6 | 0 |
| cruise, nav frozen 2 s | 0.55 | 0.291 | 0.31 | 0.31 | 6/6 | 0 |
| cruise, nav restarted | 0.55 | 0.299 | 0.309 | 0.31 | 6/6 | 0 |
| cruise, mux killed | 0.55 | 0.295 | 0.305 | 0.31 | 6/6 | 0 |
| cruise, mux killed, then a stop | 0.55 | 0.294 | 0.301 | 0.31 | 6/6 | 0 |
| cruise, mux restarted | 0.55 | 0.298 | 0.304 | 0.31 | 6/6 | 0 |
| cruise, mux frozen 2 s | 0.55 | 0.296 | 0.303 | 0.31 | 6/6 | 0 |
| cruise, second mux | 2.5 | 0.135 | 0.18 | 0.05 | 6/6 | 0 |
| cruise, nav killed, 50 old commands at once | 0.55 | 0.298 | 0.309 | 0.31 | 6/6 | 0 |
| cruise, supervisor killed | 0.75 | 0.455 | 0.509 | 0.06 | 6/6 | 0 |
| cruise, supervisor frozen 2 s | 0.75 | 0.472 | 0.507 | 0.06 | 6/6 | 0 |
| cruise, supervisor restarted | 0.75 | 0.442 | 0.512 | 0.06 | 6/6 | 0 |
| cruise, supervisor goes inactive | 0.75 | 0.455 | 0.497 | 0.10 | 6/6 | 0 |
| cruise, supervisor inactive 2 s | 0.75 | 0.497 | 0.531 | 0.08 | 6/6 | 0 |
| cruise, commands kept back 2 s, then delivered | 0.55 | 0.293 | 0.309 | 0.31 | 6/6 | 0 |
| cruise, commands kept back, nav killed, then delivered | 0.55 | 0.295 | 0.299 | 0.31 | 6/6 | 0 |
| cruise, stop signal kept back 2 s, a stop meanwhile | 0.75 | 0.461 | 0.466 | 0.05 | 6/6 | 0 |
| cruise, a recorder subscribes | - | - | - | 0.07 | - | 0 |
| cruise, gate killed | 0.55 | 0.302 | 0.311 | 0.34 | 6/6 | 0 |
| cruise, gate frozen 2 s | 0.55 | 0.302 | 0.307 | 0.33 | 6/6 | 0 |
| cruise, gate restarted | 0.55 | 0.301 | 0.31 | 0.31 | 6/6 | 0 |
| cruise, second gate | - | - | - | 0.06 | - | 0 |
| cruise, watcher killed | 0.75 | 0.473 | 0.49 | 0.05 | 6/6 | 0 |
| cruise, watcher frozen 2 s | 0.75 | 0.488 | 0.506 | 0.06 | 6/6 | 0 |
| cruise, mux frozen, nav dies meanwhile | 0.55 | 0.302 | 0.305 | 0.31 | 6/6 | 0 |
| cruise, driver frozen, nav dies meanwhile | 0.35 | 0.009 | 0.011 | 2.05 | 6/6 | 0 |
| cruise, gate frozen, nav and supervisor die meanwhile | 0.55 | 0.299 | 0.305 | 0.34 | 6/6 | 0 |
| cruise, watcher frozen, gate dies meanwhile | 0.55 | 0.06 | 0.061 | 2.01 | 6/6 | 0 |
| cruise, gate, watcher and supervisor frozen | 0.35 | 0.012 | 0.012 | 2.04 | 6/6 | 0 |
| cruise, gate, watcher and supervisor frozen, nav and supervisor die meanwhile | 0.35 | 0.006 | 0.007 | 2.03 | 6/6 | 0 |
| stop, gate, watcher and supervisor frozen, supervisor dies meanwhile | 0.35 | 0.004 | 0.007 | 0.05 | 6/6 | 0 |
| cruise, driver restarted | 1.0 | 0.035 | 0.058 | 2.07 | 6/6 | 0 |
| cruise, gate killed, another gate runs | 0.55 | 0.305 | 0.314 | 0.32 | 6/6 | 0 |
| stop, release asked while a mux with a wrong clock commands motion | 0.35 | 0.004 | 0.007 | 0.05 | 6/6 | 0 |
| cruise, watcher killed, gate frozen, watcher restarted | 1.75 | 1.02 | 1.024 | 1.56 | 6/6 | 0 |
| cruise, watcher and gate killed, watcher restarted | 1.75 | 1.015 | 1.021 | 1.56 | 6/6 | 0 |
| cruise, supervisor and mux clocks 30 ms ahead | - | - | - | 0.08 | - | 0 |
| cruise, supervisor and mux clocks 0.2 s behind | - | - | - | 0.06 | - | 0 |
| cruise, supervisor dies, its last signal comes 0.4 s late | 1.25 | 0.957 | 0.961 | 0.05 | 6/6 | 0 |
| cruise, nav dies, its last command comes 0.25 s late | 0.85 | 0.557 | 0.561 | 0.31 | 6/6 | 0 |
| cruise, clock 30 s back | - | - | - | 0.10 | - | 0 |
| cruise, clock 30 s forward | - | - | - | 0.15 | - | 0 |
| cruise, clock back six times | - | - | - | 0.09 | - | 0 |
| cruise, starved CPU 2 s | - | - | - | 0.14 | - | 0 |
| starved CPU, then a stop | 1.0 | 0.016 | 0.025 | 0.06 | 6/6 | 0 |
| cruise, 200 ms stalls of everything for 2 s | - | - | - | 0.25 | - | 0 |
| cruise, everything frozen 1 s | 0.35 | 0.006 | 0.007 | 1.04 | 6/6 | 0 |
| driver frozen 2 s, a stop meanwhile | 0.35 | 0.008 | 0.01 | 2.05 | 6/6 | 0 |
| NOT COVERED cruise, gate and watcher frozen together | 0.55 | 2.011 | 2.019 | 2.03 | - | 0 |
| NOT COVERED cruise, driver killed | 0.55 | 4.522 | 4.522 | 4.55 | - | 0 |
| NOT COVERED cruise, nav killed, old commands repeated at 20 Hz | 0.55 | 0.297 | 0.311 | 0.31 | - | 0 |

Slowest of 366 covered runs: 1.024 s (cruise, watcher killed, gate frozen, watcher restarted); 1.021 s (cruise, watcher and gate killed, watcher restarted); 0.961 s (cruise, supervisor dies, its last signal comes 0.4 s late); 0.561 s (cruise, nav dies, its last command comes 0.25 s late); 0.531 s (cruise, supervisor inactive 2 s); 0.512 s (cruise, supervisor restarted).

Latches in cases where driving was allowed (false stops).

| Case | runs | latched | causes |
|---|---|---|---|
| cruise, no fault | 9 | 0 | - |
| cruise, goal reached, silence, next goal | 6 | 0 | - |
| cruise, a recorder subscribes | 6 | 0 | - |
| cruise, second gate | 6 | 0 | - |
| cruise, supervisor and mux clocks 30 ms ahead | 6 | 0 | - |
| cruise, supervisor and mux clocks 0.2 s behind | 6 | 0 | - |
| cruise, clock 30 s back | 9 | 0 | - |
| cruise, clock 30 s forward | 6 | 0 | - |
| cruise, clock back six times | 9 | 0 | - |
| cruise, starved CPU 2 s | 6 | 0 | - |
| cruise, 200 ms stalls of everything for 2 s | 6 | 0 | - |

Cost without a fault.

| Arm | middleware | runs | driving, s | latched | longest stop in motion, s | latency p50 / p99 / max, ms | CPU gate / watcher / mux, % of a core |
|---|---|---|---|---|---|---|---|
| main | cyclone, udp | 3 | 16 | 0 | 0.0 | 0.86 / 3.03 / 3.15 | 0 / 0 / 0.9 |
| main | fast, shm | 3 | 16 | 0 | 0.0 | 1.66 / 6.69 / 6.78 | 0 / 0 / 0.72 |
| main | fast, udp | 3 | 16 | 0 | 0.0 | 1.67 / 7.23 / 18.21 | 0 / 0 / 0.54 |
| lock | cyclone, udp | 3 | 16 | 0 | 0.0 | 1.67 / 2.67 / 23.22 | 0 / 0 / 0.9 |
| lock | fast, shm | 3 | 16 | 0 | 0.0 | 0.62 / 2.88 / 3.9 | 0 / 0 / 0.72 |
| lock | fast, udp | 3 | 16 | 0 | 0.0 | 1.22 / 1.94 / 1.94 | 0 / 0 / 0.36 |
| gate | cyclone, udp | 3 | 16 | 0 | 0.0 | 2.42 / 6.14 / 8.52 | 1.09 / 0.54 / 0.72 |
| gate | fast, shm | 3 | 16 | 0 | 0.0 | 4.43 / 5.64 / 7.98 | 0.72 / 0.54 / 0.54 |
| gate | fast, udp | 3 | 16 | 0 | 0.0 | 2.31 / 13.12 / 15.82 | 1.27 / 0.54 / 0.54 |
| sport | cyclone, udp | 3 | 16 | 0 | 0.0 | 0.75 / 3.04 / 3.42 | 0.72 / 0.36 / 0.54 |
| sport | fast, shm | 3 | 16 | 0 | 0.0 | 1.23 / 3.42 / 3.73 | 1.27 / 0.54 / 0.72 |
| sport | fast, udp | 3 | 16 | 0 | 0.0 | 0.95 / 4.15 / 16.94 | 1.09 / 0.54 / 0.72 |

With the gate, a restarted driver heard its first message after 0.004 s (median), 0.879 s (worst of 24). Until then nothing can stop it, or a robot that keeps its last command.

Set-ups that never reached steady driving and were repeated: 0. Runs that never started: 0.

Gate runs in covered cases: 954, failed: 1.

- {"case": "cruise, watcher killed, gate frozen, watcher restarted", "arm": "gate", "rmw": "fast", "transport": "udp", "load1": 30.8, "refused_at_start": [], "hold": {"ok": false, "stop_s": 3.011, "never_stopped": false, "slips": 0, "after_quiet": 0, "unintended_n": 1, "unintended_s": 1.261, "max_age_s": 3.557, "longest_still_s": 0.908, "moves": [[1.6, 4.611]]}, "deadman": {"ok": true, "stop_s": 0.0, "never_stopped": false, "slips": 0, "after_quiet": 0, "unintended_n": 0, "unintended_s": 0, "max_age_s": 0.0, "longest_still_s": 3.919, "moves": []}, "gap_nav_sent_s": 0.052, "gap_driver_got_s": 3.554, "other_requests": 0, "driver_paused_s": 0.0, "gate": [], "recovery": {"latched": true, "motion_before_release": false, "release_while_commanded": "refused: something still commands motion", "released": true, "ok": true}, "setup_errors": []}
