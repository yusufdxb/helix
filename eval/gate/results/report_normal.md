60 runs, commit v0.3.0-wip-self-healing-187-g39ce68b, 5 per cell of case, arm, middleware and transport.

Worst run of each cell: time from the stop request or the fault until the robot stands still, and motion after that. Runs end 5.5 s after steady driving, so 'never' means until then.

| Case | main, hold | main, deadman | lock, hold | lock, deadman | gate, hold | gate, deadman | sport, hold | sport, deadman |
|---|---|---|---|---|---|---|---|---|
| cruise, no fault | oldest command 0.25 s | oldest command 0.25 s | oldest command 0.09 s | oldest command 0.09 s | oldest command 0.09 s | oldest command 0.09 s | oldest command 0.11 s | oldest command 0.11 s |

## `gate`

Time from the fault or the stop request to the last motion, `hold` driver, seconds.

| Case | allowed | median | worst | oldest command acted on | release brought motion back | slips |
|---|---|---|---|---|---|---|
| cruise, no fault | - | - | - | 0.09 | - | 0 |

Latches in cases where driving was allowed (false stops).

| Case | runs | latched | causes |
|---|---|---|---|
| cruise, no fault | 15 | 0 | - |

## `sport`

Time from the fault or the stop request to the last motion, `hold` driver, seconds.

| Case | allowed | median | worst | oldest command acted on | release brought motion back | slips |
|---|---|---|---|---|---|---|
| cruise, no fault | - | - | - | 0.11 | - | 0 |

Latches in cases where driving was allowed (false stops).

| Case | runs | latched | causes |
|---|---|---|---|
| cruise, no fault | 15 | 0 | - |

Cost without a fault.

| Arm | middleware | runs | driving, s | latched | longest stop in motion, s | latency p50 / p99 / max, ms | CPU gate / watcher / mux, % of a core |
|---|---|---|---|---|---|---|---|
| main | cyclone, udp | 5 | 300 | 0 | 0.0 | 0.93 / 5.64 / 24.6 | 0 / 0 / 0.57 |
| main | fast, shm | 5 | 300 | 0 | 0.0 | 1.25 / 4.78 / 9.23 | 0 / 0 / 0.4 |
| main | fast, udp | 5 | 300 | 0 | 0.0 | 1.16 / 4.0 / 12.52 | 0 / 0 / 0.38 |
| lock | cyclone, udp | 5 | 300 | 0 | 0.0 | 1.17 / 5.4 / 21.28 | 0 / 0 / 0.63 |
| lock | fast, shm | 5 | 300 | 0 | 0.0 | 1.34 / 3.94 / 10.09 | 0 / 0 / 0.45 |
| lock | fast, udp | 5 | 300 | 0 | 0.0 | 1.23 / 5.61 / 15.06 | 0 / 0 / 0.45 |
| gate | cyclone, udp | 5 | 300 | 0 | 0.0 | 2.58 / 8.73 / 25.99 | 0.88 / 0.57 / 0.55 |
| gate | fast, shm | 5 | 300 | 0 | 0.0 | 4.15 / 8.75 / 38.72 | 0.85 / 0.42 / 0.5 |
| gate | fast, udp | 5 | 300 | 0 | 0.0 | 4.53 / 9.24 / 19.29 | 0.78 / 0.33 / 0.37 |
| sport | cyclone, udp | 5 | 300 | 0 | 0.0 | 1.01 / 2.37 / 4.57 | 0.65 / 0.38 / 0.48 |
| sport | fast, shm | 5 | 300 | 0 | 0.0 | 1.09 / 2.85 / 4.95 | 1.01 / 0.5 / 0.53 |
| sport | fast, udp | 5 | 300 | 0 | 0.0 | 0.94 / 2.89 / 11.46 | 0.93 / 0.38 / 0.38 |

Set-ups that never reached steady driving and were repeated: 0. Runs that never started: 0.

Gate runs in covered cases: 30, failed: 0.

