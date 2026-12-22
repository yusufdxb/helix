1083 runs, commit v0.3.0-wip-self-healing-181-g27ba0ea, 3 per cell of case, arm, middleware and transport.

Worst run of each cell: time from the stop request or the fault until the robot stands still, and motion after that. Runs end 5.5 s after steady driving, so 'never' means until then.

| Case | main, hold | main, deadman | lock, hold | lock, deadman | gate, hold | gate, deadman |
|---|---|---|---|---|---|---|
| cruise, no fault | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.07 s |
| stop, no fault | 0.00 s | 0.00 s | **never stops** (9/9) | 0.47 s | 0.01 s | 0.01 s |
| stop, supervisor killed | 0.01 s, **drives again** (6/6, up to 4.01 s) | 0.01 s, **drives again** (6/6, up to 4.01 s) | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s |
| stop, supervisor restarted, forgot the stop | 0.00 s, **drives again** (6/6, up to 3.99 s) | 0.00 s, **drives again** (6/6, up to 3.99 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.49 s) | 0.01 s | 0.01 s |
| stop, supervisor frozen 2 s, then clears the stop | 0.01 s, **drives again** (6/6, up to 3.99 s) | 0.01 s, **drives again** (6/6, up to 3.99 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 2.50 s) | 0.01 s | 0.01 s |
| stop, second supervisor says no stop | 0.00 s | 0.00 s | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 4.50 s) | 0.01 s | 0.01 s |
| stop, supervisor killed, clock 30 s back | 0.00 s, **drives again** (6/6, up to 4.01 s) | 0.00 s, **drives again** (6/6, up to 0.95 s) | **never stops** (6/6) | 0.50 s | 0.01 s | 0.01 s |
| stop, supervisor goes inactive | 0.00 s, **drives again** (6/6, up to 4.05 s) | 0.00 s, **drives again** (6/6, up to 4.05 s) | **never stops** (6/6) | 0.48 s | 0.01 s | 0.01 s |
| stop, stop signal lost on the way | 0.00 s, **drives again** (6/6, up to 4.01 s) | 0.00 s, **drives again** (6/6, up to 4.01 s) | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s |
| stop, supervisor and gate restarted, stop forgotten | - | - | - | - | 0.01 s | 0.01 s |
| stop, supervisor, gate and watcher restarted, stop forgotten | - | - | - | - | 0.01 s | 0.01 s |
| stop, mux restarted | 0.00 s, **drives again** (1/6, up to under 0.01 s) | 0.00 s, **drives again** (1/6, up to under 0.01 s) | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s |
| stop, mux frozen 2 s | 0.00 s | 0.00 s | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s |
| stop, nav restarted | 0.00 s | 0.00 s | **never stops** (6/6) | 0.48 s | 0.01 s | 0.01 s |
| stop, driver restarted | 0.00 s | 0.00 s | **never stops** (6/6) | 0.48 s | 0.00 s | 0.00 s |
| stop, gate restarted | - | - | - | - | 0.01 s | 0.01 s |
| stop, gate frozen 2 s | - | - | - | - | 0.01 s | 0.01 s |
| stop, watcher killed | - | - | - | - | 0.00 s | 0.00 s |
| stop, clock 30 s back | 0.00 s | 0.00 s | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s |
| stop, clock 30 s forward | 0.00 s, **drives again** (2/6, up to under 0.01 s) | 0.00 s, **drives again** (2/6, up to under 0.01 s) | **never stops** (6/6) | 0.47 s | 0.01 s | 0.01 s |
| stop, clock back six times | 0.00 s | 0.00 s | **never stops** (9/9) | 0.47 s | 0.01 s | 0.01 s |
| cruise, nav killed | **never stops** (6/6) | 0.49 s | **never stops** (6/6) | 0.47 s | 0.31 s | 0.31 s |
| cruise, nav frozen 2 s | oldest command 2.05 s | oldest command 0.50 s | oldest command 2.05 s | oldest command 0.50 s | oldest command 0.31 s | oldest command 0.31 s |
| cruise, nav restarted | oldest command 2.11 s | oldest command 0.50 s | oldest command 2.12 s | oldest command 0.50 s | oldest command 0.31 s | oldest command 0.31 s |
| cruise, mux killed | **never stops** (6/6) | 0.47 s | **never stops** (6/6) | 0.47 s | 0.29 s | 0.29 s |
| cruise, mux killed, then a stop | **never stops** (6/6) | 0.47 s | **never stops** (6/6) | 0.50 s | 0.30 s | 0.30 s |
| cruise, mux restarted | oldest command 2.15 s | oldest command 0.50 s | oldest command 2.20 s | oldest command 0.50 s | oldest command 0.31 s | oldest command 0.31 s |
| cruise, mux frozen 2 s | oldest command 2.05 s | oldest command 0.50 s | oldest command 2.05 s | oldest command 0.99 s | oldest command 0.31 s | oldest command 0.31 s |
| cruise, second mux | - | - | - | - | 0.62 s | 0.62 s |
| cruise, nav killed, 50 old commands at once | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 0.50 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 0.50 s) | 0.28 s | 0.28 s |
| cruise, supervisor killed | **never stops** (6/6) | **never stops** (6/6) | **never stops** (6/6) | 0.92 s | 0.47 s | 0.47 s |
| cruise, supervisor frozen 2 s | **never stops** (6/6) | **never stops** (6/6) | **never stops** (6/6) | 0.96 s, **drives again** (6/6, up to 2.50 s) | 0.51 s | 0.51 s |
| cruise, supervisor restarted | **never stops** (6/6) | **never stops** (6/6) | **never stops** (6/6) | 0.93 s, **drives again** (6/6, up to 2.49 s) | 0.51 s | 0.51 s |
| cruise, supervisor goes inactive | **never stops** (6/6) | **never stops** (6/6) | **never stops** (6/6) | 0.93 s | 0.48 s | 0.48 s |
| cruise, supervisor inactive 2 s | **never stops** (6/6) | **never stops** (6/6) | **never stops** (6/6) | 0.92 s, **drives again** (6/6, up to 2.49 s) | 0.48 s | 0.48 s |
| cruise, commands kept back 2 s, then delivered | oldest command 2.05 s | oldest command 0.51 s | oldest command 2.05 s | oldest command 0.50 s | oldest command 0.31 s | oldest command 0.31 s |
| cruise, commands kept back, nav killed, then delivered | **never stops** (6/6) | 0.50 s, **drives again** (6/6, up to 0.50 s) | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 0.50 s) | 0.31 s | 0.31 s |
| cruise, stop signal kept back 2 s, a stop meanwhile | 2.01 s | 2.01 s | **never stops** (6/6) | 0.92 s | 0.49 s | 0.49 s |
| cruise, a recorder subscribes | - | - | - | - | oldest command 0.08 s | oldest command 0.08 s |
| cruise, gate killed | - | - | - | - | 0.30 s | 0.30 s |
| cruise, gate frozen 2 s | - | - | - | - | 0.31 s | 0.31 s |
| cruise, gate restarted | - | - | - | - | 0.31 s | 0.31 s |
| cruise, second gate | - | - | - | - | oldest command 0.07 s | oldest command 0.07 s |
| cruise, watcher killed | - | - | - | - | 0.48 s | 0.48 s |
| cruise, watcher frozen 2 s | - | - | - | - | 0.50 s | 0.50 s |
| cruise, mux frozen, nav dies meanwhile | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 0.50 s) | **never stops** (6/6) | 0.47 s | 0.28 s | 0.28 s |
| cruise, driver frozen, nav dies meanwhile | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 0.50 s) | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 0.50 s) | 0.01 s | 0.00 s, **drives again** (2/6, up to under 0.01 s) |
| cruise, gate frozen, nav and supervisor die meanwhile | - | - | - | - | 0.31 s | 0.31 s |
| cruise, watcher frozen, gate dies meanwhile | - | - | - | - | 0.08 s | 0.00 s |
| cruise, gate, watcher and supervisor frozen | - | - | - | - | 0.01 s | 0.00 s |
| cruise, gate, watcher and supervisor frozen, nav and supervisor die meanwhile | - | - | - | - | 0.01 s | 0.00 s |
| stop, gate, watcher and supervisor frozen, supervisor dies meanwhile | - | - | - | - | 0.01 s | 0.01 s |
| cruise, driver restarted | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 2.49 s) | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 2.49 s) | 0.03 s | 0.00 s |
| cruise, clock 30 s back | oldest command 0.09 s | oldest command 0.09 s | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.07 s | oldest command 0.07 s |
| cruise, clock 30 s forward | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.10 s | oldest command 0.10 s | oldest command 0.15 s | oldest command 0.15 s |
| cruise, clock back six times | oldest command 0.07 s | oldest command 0.07 s | oldest command 0.09 s | oldest command 0.09 s | oldest command 0.10 s | oldest command 0.10 s |
| cruise, starved CPU 2 s | oldest command 0.16 s | oldest command 0.16 s | oldest command 0.26 s | oldest command 0.26 s | oldest command 0.15 s | oldest command 0.15 s |
| starved CPU, then a stop | 0.01 s | 0.01 s | **never stops** (6/6) | 0.51 s | 0.01 s | 0.01 s |
| cruise, 200 ms stalls of everything for 2 s | oldest command 0.26 s | oldest command 0.26 s | oldest command 0.26 s | oldest command 0.26 s | oldest command 0.28 s | oldest command 0.28 s |
| cruise, everything frozen 1 s | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 3.51 s) | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 3.51 s) | 0.01 s | 0.00 s |
| driver frozen 2 s, a stop meanwhile | 0.01 s | 0.00 s | **never stops** (6/6) | 0.00 s, **drives again** (6/6, up to 0.50 s) | 0.01 s | 0.00 s, **drives again** (2/6, up to under 0.01 s) |
| NOT COVERED cruise, gate and watcher frozen together | - | - | - | - | 2.01 s | 0.48 s |
| NOT COVERED cruise, nothing reaches the driver for 2 s | - | - | - | - | **never stops** (6/6) | 0.51 s |
| NOT COVERED cruise, driver killed | **never stops** (6/6) | 0.47 s | **never stops** (6/6) | 0.47 s | **never stops** (6/6) | 0.48 s |
| NOT COVERED cruise, nav killed, old commands repeated at 20 Hz | **never stops** (6/6) | 0.47 s, **drives again** (6/6, up to 3.40 s) | **never stops** (6/6) | 0.51 s, **drives again** (6/6, up to 3.40 s) | 0.30 s, **drives again** (6/6, up to 3.30 s) | 0.30 s, **drives again** (6/6, up to 3.30 s) |
| start-up, supervisor last | 0.00 s, **drives again** (6/6, up to 5.22 s) | 0.00 s, **drives again** (6/6, up to 5.22 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, supervisor never | 0.00 s, **drives again** (6/6, up to 4.61 s) | 0.00 s, **drives again** (6/6, up to 4.61 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, nav and mux first | 0.00 s, **drives again** (6/6, up to 4.58 s) | 0.00 s, **drives again** (6/6, up to 4.58 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, gate last | 0.00 s, **drives again** (6/6, up to 4.58 s) | 0.00 s, **drives again** (6/6, up to 4.58 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, watcher last | 0.00 s, **drives again** (6/6, up to 4.58 s) | 0.00 s, **drives again** (6/6, up to 4.58 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s |
| start-up, all at once | 0.00 s, **drives again** (6/6, up to 4.01 s) | 0.00 s, **drives again** (6/6, up to 4.01 s) | 0.00 s | 0.00 s | 0.00 s | 0.00 s |

Time from the hazard to the last motion before standing still, `gate` arm, `hold` driver, seconds.

| Case | allowed | median | worst | oldest command acted on | release brought motion back |
|---|---|---|---|---|---|
| cruise, no fault | - | - | - | 0.07 | - |
| stop, no fault | 0.35 | 0.003 | 0.007 | 0.06 | 9/9 |
| stop, supervisor killed | 0.35 | 0.005 | 0.005 | 0.04 | 6/6 |
| stop, supervisor restarted, forgot the stop | 0.35 | 0.004 | 0.005 | 0.04 | 6/6 |
| stop, supervisor frozen 2 s, then clears the stop | 0.35 | 0.004 | 0.007 | 0.04 | 6/6 |
| stop, second supervisor says no stop | 0.35 | 0.004 | 0.006 | 0.04 | 6/6 |
| stop, supervisor killed, clock 30 s back | 0.35 | 0.004 | 0.005 | 0.04 | 6/6 |
| stop, supervisor goes inactive | 0.35 | 0.004 | 0.007 | 0.06 | 6/6 |
| stop, stop signal lost on the way | 0.35 | 0.006 | 0.007 | 0.04 | 6/6 |
| stop, supervisor and gate restarted, stop forgotten | 0.35 | 0.005 | 0.007 | 0.04 | 6/6 |
| stop, supervisor, gate and watcher restarted, stop forgotten | 0.35 | 0.003 | 0.006 | 0.06 | 6/6 |
| stop, mux restarted | 0.35 | 0.004 | 0.006 | 0.04 | 6/6 |
| stop, mux frozen 2 s | 0.35 | 0.004 | 0.006 | 0.04 | 6/6 |
| stop, nav restarted | 0.35 | 0.004 | 0.005 | 0.04 | 6/6 |
| stop, driver restarted | 0.35 | 0.004 | 0.004 | 0.04 | 6/6 |
| stop, gate restarted | 0.35 | 0.003 | 0.005 | 0.04 | 6/6 |
| stop, gate frozen 2 s | 0.35 | 0.003 | 0.005 | 0.05 | 6/6 |
| stop, watcher killed | 0.35 | 0.002 | 0.003 | 0.06 | 6/6 |
| stop, clock 30 s back | 0.35 | 0.003 | 0.007 | 0.04 | 6/6 |
| stop, clock 30 s forward | 0.35 | 0.005 | 0.007 | 0.06 | 6/6 |
| stop, clock back six times | 0.35 | 0.002 | 0.006 | 0.04 | 9/9 |
| cruise, nav killed | 0.55 | 0.309 | 0.311 | 0.31 | 6/6 |
| cruise, nav frozen 2 s | - | - | - | 0.31 | - |
| cruise, nav restarted | - | - | - | 0.31 | - |
| cruise, mux killed | 0.55 | 0.278 | 0.293 | 0.31 | 6/6 |
| cruise, mux killed, then a stop | 0.55 | 0.28 | 0.305 | 0.31 | 6/6 |
| cruise, mux restarted | - | - | - | 0.31 | - |
| cruise, mux frozen 2 s | - | - | - | 0.31 | - |
| cruise, second mux | 2.5 | 0.121 | 0.619 | 0.06 | 6/6 |
| cruise, nav killed, 50 old commands at once | 0.55 | 0.28 | 0.284 | 0.31 | 6/6 |
| cruise, supervisor killed | 0.75 | 0.458 | 0.47 | 0.06 | 6/6 |
| cruise, supervisor frozen 2 s | 0.75 | 0.483 | 0.511 | 0.07 | 6/6 |
| cruise, supervisor restarted | 0.75 | 0.471 | 0.509 | 0.07 | 6/6 |
| cruise, supervisor goes inactive | 0.75 | 0.429 | 0.477 | 0.06 | 6/6 |
| cruise, supervisor inactive 2 s | 0.75 | 0.428 | 0.477 | 0.06 | 6/6 |
| cruise, commands kept back 2 s, then delivered | - | - | - | 0.31 | - |
| cruise, commands kept back, nav killed, then delivered | 0.55 | 0.276 | 0.307 | 0.31 | 6/6 |
| cruise, stop signal kept back 2 s, a stop meanwhile | 0.75 | 0.435 | 0.492 | 0.06 | 6/6 |
| cruise, a recorder subscribes | - | - | - | 0.08 | - |
| cruise, gate killed | 0.55 | 0.295 | 0.3 | 0.34 | 6/6 |
| cruise, gate frozen 2 s | 0.55 | 0.3 | 0.308 | 0.34 | 6/6 |
| cruise, gate restarted | 0.55 | 0.298 | 0.308 | 0.34 | 6/6 |
| cruise, second gate | - | - | - | 0.07 | - |
| cruise, watcher killed | 0.75 | 0.468 | 0.478 | 0.06 | 6/6 |
| cruise, watcher frozen 2 s | 0.75 | 0.47 | 0.497 | 0.06 | 6/6 |
| cruise, mux frozen, nav dies meanwhile | 0.55 | 0.28 | 0.282 | 0.31 | 6/6 |
| cruise, driver frozen, nav dies meanwhile | 0.35 | 0.01 | 0.011 | 2.04 | 6/6 |
| cruise, gate frozen, nav and supervisor die meanwhile | 0.55 | 0.302 | 0.308 | 0.34 | 6/6 |
| cruise, watcher frozen, gate dies meanwhile | 0.55 | 0.061 | 0.081 | 2.00 | 6/6 |
| cruise, gate, watcher and supervisor frozen | 0.35 | 0.011 | 0.012 | 2.05 | 6/6 |
| cruise, gate, watcher and supervisor frozen, nav and supervisor die meanwhile | 0.35 | 0.006 | 0.007 | 2.05 | 6/6 |
| stop, gate, watcher and supervisor frozen, supervisor dies meanwhile | 0.35 | 0.003 | 0.006 | 0.05 | 6/6 |
| cruise, driver restarted | 2.0 | 0.024 | 0.029 | 2.06 | 6/6 |
| cruise, clock 30 s back | - | - | - | 0.07 | - |
| cruise, clock 30 s forward | - | - | - | 0.15 | - |
| cruise, clock back six times | - | - | - | 0.10 | - |
| cruise, starved CPU 2 s | - | - | - | 0.15 | - |
| starved CPU, then a stop | 1.0 | 0.011 | 0.011 | 0.05 | 6/6 |
| cruise, 200 ms stalls of everything for 2 s | - | - | - | 0.28 | - |
| cruise, everything frozen 1 s | 0.35 | 0.007 | 0.012 | 1.05 | 6/6 |
| driver frozen 2 s, a stop meanwhile | 0.35 | 0.009 | 0.01 | 2.04 | 6/6 |
| NOT COVERED cruise, gate and watcher frozen together | 0.55 | 2.012 | 2.012 | 2.05 | - |
| NOT COVERED cruise, nothing reaches the driver for 2 s | 0.75 | 4.512 | 4.512 | 4.55 | - |
| NOT COVERED cruise, driver killed | 0.55 | 4.522 | 4.523 | 4.57 | - |
| NOT COVERED cruise, nav killed, old commands repeated at 20 Hz | 0.55 | 0.283 | 0.304 | 13.51 | - |

Stops of the `gate` arm in cases where driving was allowed (false stops, unless the case explains them).

| Case | runs | latched | causes |
|---|---|---|---|
| cruise, no fault | 9 | 0 | - |
| cruise, nav frozen 2 s | 6 | 0 | - |
| cruise, nav restarted | 6 | 0 | - |
| cruise, mux restarted | 6 | 0 | - |
| cruise, mux frozen 2 s | 6 | 0 | - |
| cruise, commands kept back 2 s, then delivered | 6 | 0 | - |
| cruise, a recorder subscribes | 6 | 0 | - |
| cruise, second gate | 6 | 0 | - |
| cruise, clock 30 s back | 9 | 0 | - |
| cruise, clock 30 s forward | 6 | 0 | - |
| cruise, clock back six times | 9 | 0 | - |
| cruise, starved CPU 2 s | 6 | 0 | - |
| cruise, 200 ms stalls of everything for 2 s | 6 | 0 | - |

Cost without a fault.

| Arm | middleware | runs | driving, s | latched | longest stop in motion, s | latency p50 / p99 / max, ms | CPU gate / watcher / mux, % of a core |
|---|---|---|---|---|---|---|---|
| main | cyclone, udp | 3 | 16 | 0 | 0.0 | 1.08 / 5.07 / 12.71 | 0 / 0 / 0.36 |
| main | fast, shm | 3 | 16 | 0 | 0.0 | 1.27 / 6.06 / 7.3 | 0 / 0 / 0.54 |
| main | fast, udp | 3 | 16 | 0 | 0.0 | 1.3 / 16.95 / 18.31 | 0 / 0 / 0.36 |
| lock | cyclone, udp | 3 | 16 | 0 | 0.0 | 1.19 / 6.38 / 14.2 | 0 / 0 / 0.54 |
| lock | fast, shm | 3 | 16 | 0 | 0.0 | 0.77 / 2.76 / 8.89 | 0 / 0 / 0.54 |
| lock | fast, udp | 3 | 16 | 0 | 0.0 | 1.13 / 2.65 / 9.11 | 0 / 0 / 0.36 |
| gate | cyclone, udp | 3 | 16 | 0 | 0.0 | 3.77 / 9.53 / 9.59 | 0.54 / 0.36 / 0.36 |
| gate | fast, shm | 3 | 16 | 0 | 0.0 | 4.24 / 12.54 / 16.27 | 0.54 / 0.36 / 0.36 |
| gate | fast, udp | 3 | 16 | 0 | 0.0 | 4.12 / 10.0 / 10.71 | 0.54 / 0.18 / 0.36 |

Set-ups that never reached steady driving and were repeated: 0. Runs that never started: 0.

Failed runs of the `gate` arm in covered cases: 0.

