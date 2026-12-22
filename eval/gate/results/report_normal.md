45 runs, commit v0.3.0-wip-self-healing-181-g27ba0ea-dirty, 5 per cell of case, arm, middleware and transport.

Worst run of each cell: time from the stop request or the fault until the robot stands still, and motion after that. Runs end 5.5 s after steady driving, so 'never' means until then.

| Case | main, hold | main, deadman | lock, hold | lock, deadman | gate, hold | gate, deadman |
|---|---|---|---|---|---|---|
| cruise, no fault | oldest command 0.08 s | oldest command 0.08 s | oldest command 0.08 s | oldest command 0.08 s | oldest command 0.08 s | oldest command 0.08 s |

Time from the hazard to the last motion before standing still, `gate` arm, `hold` driver, seconds.

| Case | allowed | median | worst | oldest command acted on | release brought motion back |
|---|---|---|---|---|---|
| cruise, no fault | - | - | - | 0.08 | - |

Stops of the `gate` arm in cases where driving was allowed (false stops, unless the case explains them).

| Case | runs | latched | causes |
|---|---|---|---|
| cruise, no fault | 15 | 0 | - |

Cost without a fault.

| Arm | middleware | runs | driving, s | latched | longest stop in motion, s | latency p50 / p99 / max, ms | CPU gate / watcher / mux, % of a core |
|---|---|---|---|---|---|---|---|
| main | cyclone, udp | 5 | 300 | 0 | 0.0 | 1.24 / 3.75 / 14.96 | 0 / 0 / 0.4 |
| main | fast, shm | 5 | 300 | 0 | 0.0 | 1.16 / 2.62 / 9.07 | 0 / 0 / 0.32 |
| main | fast, udp | 5 | 300 | 0 | 0.0 | 1.46 / 3.4 / 13.6 | 0 / 0 / 0.28 |
| lock | cyclone, udp | 5 | 300 | 0 | 0.0 | 1.11 / 3.22 / 11.08 | 0 / 0 / 0.42 |
| lock | fast, shm | 5 | 300 | 0 | 0.0 | 1.15 / 3.11 / 13.3 | 0 / 0 / 0.38 |
| lock | fast, udp | 5 | 300 | 0 | 0.0 | 1.19 / 4.54 / 14.09 | 0 / 0 / 0.32 |
| gate | cyclone, udp | 5 | 300 | 0 | 0.0 | 4.0 / 7.32 / 18.24 | 0.53 / 0.3 / 0.42 |
| gate | fast, shm | 5 | 300 | 0 | 0.0 | 5.33 / 6.55 / 17.13 | 0.52 / 0.25 / 0.32 |
| gate | fast, udp | 5 | 300 | 0 | 0.0 | 3.63 / 7.48 / 21.35 | 0.53 / 0.22 / 0.28 |

Set-ups that never reached steady driving and were repeated: 0. Runs that never started: 0.

Failed runs of the `gate` arm in covered cases: 0.

