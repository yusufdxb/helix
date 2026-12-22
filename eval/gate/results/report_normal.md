45 runs, commit v0.3.0-wip-self-healing-174-g5029fd9-dirty, 5 per cell of case, arm, middleware and transport.

Worst run of each cell: time from the stop request or the fault until the robot stands still, and motion after that. Runs end 5.5 s after steady driving, so 'never' means until then.

| Case | main, hold | main, deadman | lock, hold | lock, deadman | gate, hold | gate, deadman |
|---|---|---|---|---|---|---|
| cruise, no fault | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.06 s | oldest command 0.06 s |

Time from the hazard to the last motion before standing still, `gate` arm, `hold` driver, seconds.

| Case | allowed | median | worst | oldest command acted on | release brought motion back |
|---|---|---|---|---|---|
| cruise, no fault | - | - | - | 0.06 | - |

Stops of the `gate` arm in cases where driving was allowed (false stops, unless the case explains them).

| Case | runs | latched | causes |
|---|---|---|---|
| cruise, no fault | 15 | 0 | - |

Cost without a fault.

| Arm | middleware | runs | driving, s | latched | longest stop in motion, s | latency p50 / p99 / max, ms | CPU gate / watcher / mux, % of a core |
|---|---|---|---|---|---|---|---|
| main | cyclone, udp | 5 | 300 | 0 | 0.0 | 1.13 / 2.41 / 9.01 | 0 / 0 / 0.33 |
| main | fast, shm | 5 | 300 | 0 | 0.0 | 1.6 / 2.67 / 8.05 | 0 / 0 / 0.3 |
| main | fast, udp | 5 | 300 | 0 | 0.0 | 1.16 / 2.39 / 8.29 | 0 / 0 / 0.32 |
| lock | cyclone, udp | 5 | 300 | 0 | 0.0 | 1.47 / 2.42 / 10.0 | 0 / 0 / 0.38 |
| lock | fast, shm | 5 | 300 | 0 | 0.0 | 1.17 / 2.21 / 7.97 | 0 / 0 / 0.35 |
| lock | fast, udp | 5 | 300 | 0 | 0.0 | 0.83 / 3.77 / 11.12 | 0 / 0 / 0.3 |
| gate | cyclone, udp | 5 | 300 | 0 | 0.0 | 4.49 / 6.84 / 12.05 | 0.45 / 0.3 / 0.37 |
| gate | fast, shm | 5 | 300 | 0 | 0.0 | 5.61 / 6.29 / 12.81 | 0.45 / 0.25 / 0.28 |
| gate | fast, udp | 5 | 300 | 0 | 0.0 | 4.34 / 6.86 / 12.53 | 0.43 / 0.23 / 0.28 |

Set-ups that never reached steady driving and were repeated: 0. Runs that never started: 0.

Failed runs of the `gate` arm in covered cases: 0.

