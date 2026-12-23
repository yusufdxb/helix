400 runs, commit v0.3.0-wip-self-healing-187-g39ce68b.

Two faults at once, `gate`: 396 of 400 runs met the criterion, 367 different pairs, orders and gaps. Slips: 0.

Time from the first fault to the last motion, `hold` driver, seconds.

| | runs | median | worst |
|---|---|---|---|
| gate and watcher both down | 30 | 2.009 | 3.025 (pair, watch restart, gate kill 0.1 s later, fast) |
| driver away | 114 | 2.009 | 6.02 (pair, watch respawn, driver freeze 0.1 s later, cyclone) |
| all other pairs | 256 | 0.301 | 0.708 (pair, watch respawn, mux freeze 0.4 s later, cyclone) |

With the gate, a restarted driver heard its first message after 0.004 s (median), 0.142 s (worst of 76). Until then nothing can stop it, or a robot that keeps its last command.

Set-ups that never reached steady driving and were repeated: 0. Runs that never started: 0.

Gate runs in covered cases: 400, failed: 4.

- {"case": "pair, watch respawn, driver freeze 0.1 s later", "arm": "gate", "rmw": "cyclone", "transport": "udp", "load1": 11.4, "refused_at_start": [], "hold": {"ok": false, "stop_s": 6.02, "never_stopped": true, "slips": 0, "after_quiet": 0, "unintended_n": 1, "unintended_s": 3.02, "max_age_s": 1.913, "longest_still_s": 0.0, "moves": [[1.0, 7.02]]}, "deadman": {"ok": false, "stop_s": 0.597, "never_stopped": false, "slips": 0, "after_quiet": 0, "unintended_n": 1, "unintended_s": 3.02, "max_age_s": 1.863, "longest_still_s": 1.411, "moves": [[1.0, 1.597], [3.008, 7.02]]}, "gap_nav_sent_s": 0.05, "gap_driver_got_s": 1.911, "other_requests": 0, "driver_paused_s": 1.909, "gate": [], "recovery": {"latched": false, "motion_before_release": false, "release_while_commanded": "", "released": false, "ok": true}, "setup_errors": []}
- {"case": "pair, watch respawn, driver freeze 0 s later", "arm": "gate", "rmw": "fast", "transport": "udp", "load1": 14.6, "refused_at_start": [], "hold": {"ok": false, "stop_s": 6.019, "never_stopped": true, "slips": 0, "after_quiet": 0, "unintended_n": 1, "unintended_s": 3.019, "max_age_s": 2.01, "longest_still_s": 0.0, "moves": [[1.0, 7.019]]}, "deadman": {"ok": false, "stop_s": 0.502, "never_stopped": false, "slips": 0, "after_quiet": 0, "unintended_n": 1, "unintended_s": 3.019, "max_age_s": 1.96, "longest_still_s": 1.506, "moves": [[1.0, 1.502], [3.008, 7.019]]}, "gap_nav_sent_s": 0.05, "gap_driver_got_s": 2.006, "other_requests": 0, "driver_paused_s": 2.004, "gate": [], "recovery": {"latched": false, "motion_before_release": false, "release_while_commanded": "", "released": false, "ok": true}, "setup_errors": []}
- {"case": "pair, watch respawn, gate restart 0.1 s later", "arm": "gate", "rmw": "fast", "transport": "udp", "load1": 28.6, "refused_at_start": [], "hold": {"ok": false, "stop_s": 2.095, "never_stopped": false, "slips": 0, "after_quiet": 0, "unintended_n": 1, "unintended_s": 0.095, "max_age_s": 2.003, "longest_still_s": 3.925, "moves": [[1.0, 3.095]]}, "deadman": {"ok": true, "stop_s": 0.598, "never_stopped": false, "slips": 0, "after_quiet": 0, "unintended_n": 0, "unintended_s": 0, "max_age_s": 0.505, "longest_still_s": 5.422, "moves": [[1.0, 1.598]]}, "gap_nav_sent_s": 0.059, "gap_driver_got_s": 1.997, "other_requests": 0, "driver_paused_s": 0.0, "gate": [[4.096, "latched", "start,supervisor_lost,watch_lost,no_driver"]], "recovery": {"latched": true, "motion_before_release": false, "release_while_commanded": "refused: something still commands motion", "released": true, "ok": true}, "setup_errors": []}
- {"case": "pair, watch kill, gate respawn 0.1 s later", "arm": "gate", "rmw": "fast", "transport": "udp", "load1": 41.4, "refused_at_start": [], "hold": {"ok": false, "stop_s": 2.887, "never_stopped": false, "slips": 0, "after_quiet": 0, "unintended_n": 1, "unintended_s": 0.787, "max_age_s": 2.794, "longest_still_s": 3.142, "moves": [[1.0, 3.887]]}, "deadman": {"ok": true, "stop_s": 0.597, "never_stopped": false, "slips": 0, "after_quiet": 0, "unintended_n": 0, "unintended_s": 0, "max_age_s": 0.504, "longest_still_s": 5.432, "moves": [[1.0, 1.597]]}, "gap_nav_sent_s": 0.07, "gap_driver_got_s": 2.79, "other_requests": 0, "driver_paused_s": 0.0, "gate": [[3.893, "latched", "start,supervisor_lost,watch_lost,no_driver"]], "recovery": {"latched": true, "motion_before_release": false, "release_while_commanded": "refused: something still commands motion", "released": true, "ok": true}, "setup_errors": []}
