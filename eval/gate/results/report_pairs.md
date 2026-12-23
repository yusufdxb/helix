400 runs, commit v0.3.0-wip-self-healing-195-g065ad9e.

Two faults at once, `gate`: 400 of 400 runs met the criterion, 367 different pairs, orders and gaps. Slips: 0.

Time from the first fault to the last motion, `hold` driver, seconds.

| | runs | median | worst |
|---|---|---|---|
| gate and watcher both down | 30 | 1.365 | 3.024 (pair, watch restart, gate kill 0.1 s later, fast) |
| driver away | 114 | 2.009 | 3.12 (pair, watch respawn, driver restart 0.1 s later, fast) |
| all other pairs | 256 | 0.302 | 0.695 (pair, sup restart, gate freeze 0.4 s later, cyclone) |

With the gate, a restarted driver heard its first message after 0.004 s (median), 1.097 s (worst of 76). Until then nothing can stop it, or a robot that keeps its last command.

Set-ups that never reached steady driving and were repeated: 0. Runs that never started: 0.

Gate runs in covered cases: 400, failed: 0.

