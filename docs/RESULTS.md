# Results

Detail moved from the front-page README. Evidence documents: [GO2_HARDWARE_EVIDENCE.md](GO2_HARDWARE_EVIDENCE.md), [HARDWARE_EXPERIMENT_INDEX.md](HARDWARE_EXPERIMENT_INDEX.md), [closed_loop_demo.md](closed_loop_demo.md), [cpp_parity_summary.md](cpp_parity_summary.md). Benchmark methodology: [../RESULTS.md](../RESULTS.md).

## Hardware trials

Target platform: Unitree GO2 quadruped with an NVIDIA Jetson Orin NX 16 GB
companion computer. The sensing and recovery logic is platform-independent;
adapter nodes isolate the robot-specific telemetry.

Eight on-robot trials (2026-04-03 to 2026-04-23):

- **2026-04-03**. Trial: 1; Setup: PC observing the live GO2 graph with a passive adapter; Result: Real `FaultEvent` detection from LiDAR rate anomalies on the GO2 via the adapter (4 events); Evidence: [`docs/GO2_HARDWARE_EVIDENCE.md`](GO2_HARDWARE_EVIDENCE.md)
- **2026-04-06**. Trial: 2; Setup: Same setup, 3 days later; algorithmic benchmarks on the Jetson Orin NX; Result: Detection reproduced (2 new events); Jetson benchmarks reproduced within 1% of Trial 1 (62-64K samples/sec across Trials 1 and 7); Evidence: [`docs/HARDWARE_EXPERIMENT_INDEX.md`](HARDWARE_EXPERIMENT_INDEX.md)
- **2026-04-15**. Trial: 5; Setup: HELIX lifecycle nodes running persistently on the Jetson alongside the live GO2 stack; Result: 30-minute persistent deployment with all success criteria green; separate 12-minute ground-truth injection run: ~1.8 s end-to-end detection latency, sensing tier only (3 `helix_core` nodes, no adapters, diagnosis or recovery); Evidence: [`docs/GO2_HARDWARE_EVIDENCE.md`](GO2_HARDWARE_EVIDENCE.md)
- **2026-04-17**. Trial: 7; Setup: 1-hour run on the Jetson; Result: RSS plateau, refuting earlier leak concerns; IMU-excluded overhead: 6-node sum from 47.6% to 5.86% core CPU (-88%); Evidence: [`docs/GO2_HARDWARE_EVIDENCE.md`](GO2_HARDWARE_EVIDENCE.md)
- **2026-04-23**. Trial: 8; Setup: Full SENSE to RECOVER stack on the Jetson, live GO2, idle robot; Result: Closed loop in software: 30 faults leading to 14 recovery hints (R1 STOP_AND_HOLD and R2 RESUME) leading to 14 audited actions (allowlist and cooldown), 3,064 zero-twist commands (no downstream subscriber), 9 STOP_AND_HOLD events in 7m19s; Evidence: [`docs/closed_loop_demo.md`](closed_loop_demo.md)
- **2026-04-23**. Trial: 8; Setup: 30-min C++ anomaly-detector parity run; Result: RSS 42.51 MB to 19.81 MB (-53.4%) and CPU 2.21% to 0.80% (-63.8%) vs the Python 2026-04-17 plateau (RSS ratio 46.6%, against the 30% design target); Evidence: [`docs/cpp_parity_summary.md`](cpp_parity_summary.md)

Trial 4 (2026-04-14) and Trial 6 (2026-04-16) are recorded in the evidence document.

Full evidence, scope, and limitations: [`docs/GO2_HARDWARE_EVIDENCE.md`](GO2_HARDWARE_EVIDENCE.md).

## Benchmarks

Six benchmarks evaluate the sensing components.

- **Algorithmic throughput**. Key Result: ~81K samples/sec (PC i7-7700), ~64K (Jetson Orin NX); ROS 2?: No
- **End-to-end ROS 2 latency**. Key Result: 1.16 ms mean (p95: 1.24 ms); ROS 2?: Yes
- **Realistic anomaly detection**. Key Result: 96.5% TPR at 0% FPR with marginal anomalies at the benchmark Z=3.0 (the shipped Z=4.0 gives 8.0% TPR on the same scenario); 0% TPR for 3-sigma in Laplace noise at Z=3.0; ROS 2?: No
- **Log parser accuracy**. Key Result: 22/22 correct; ~777K msg/sec (PC), ~156K (Jetson Orin NX); ROS 2?: No
- **GO2 attachability**. Key Result: 1/4 HELIX inputs natively available; 54 topics adaptable; ROS 2?: No
- **Adapter-based detection**. Key Result: 4 real FaultEvents from a live GO2 LiDAR rate anomaly; ROS 2?: Yes

Full results, methodology, and caveats: [RESULTS.md](../RESULTS.md). Known
limitations: [`docs/LIMITATIONS.md`](LIMITATIONS.md).

## The detector is blind, not twitchy

The main result in this repo is not that the closed loop works,
it is what [`analysis/`](../analysis/) found when it finally measured the shipped
anomaly detector instead of tuning it by feel. At `zscore_threshold: 4.0`,
`window_size: 60` (the shipped config), replaying 62 synthetic fault
injections onto real idle GO2 telemetry:

- **Topic death**. Shipped (thr 4.0, W 60): 62 / 62; Proposed (thr 3.5, W 120): 62 / 62
- **10-sigma sustained step**. Shipped (thr 4.0, W 60): 1 / 62; Proposed (thr 3.5, W 120): 60 / 62
- **50 percent rate collapse**. Shipped (thr 4.0, W 60): 0 / 62; Proposed (thr 3.5, W 120): 62 / 62

Both operating points measure 0.0 false alarms per hour on 901.5 s of real
idle telemetry (a later loaded standing capture did not confirm this for the
proposed point: 4 `rate_hz/gnss` false faults, see
[`analysis/README.md`](../analysis/README.md) section 7), and both hold the same 2.5 s median detection latency. The
mechanism is self-masking: the z-score is scored against a rolling window that
the sustained fault itself is filling, so the score decays back below
threshold at roughly the same instant `min_anomaly_duration_s` first permits
an emission to fire. `window_size` was the parameter that controlled this and
it had never been swept before this analysis.

<p align="center">
  <img src="../analysis/results/helix_operating_point.png" width="820" alt="HELIX anomaly detector measured operating point: false-alarm rate on real idle telemetry vs synthetic detection rate, across 570 swept configurations">
</p>

<p align="center">
  <img src="../analysis/results/helix_selfmasking.png" width="600" alt="Why the shipped detector self-masks: the z-score decays below threshold as the sustained fault fills its own rolling window">
</p>

This is a measurement on recorded GO2 telemetry with synthetic injected faults; the shipped config is unchanged, and adopting the proposed point is item 2 on the Roadmap. Read
[`analysis/README.md`](../analysis/README.md) before quoting any number above.
It reports that these idle baselines are roughly 6x quieter than the
2026-04-23 trial (so the false-alarm figures are a lower bound) and that
`rate_hz/utlidar_robot_odom`, the metric responsible for 5 of that trial's
9 real stops, appears in no idle capture analyzed.

## The runtime console

[`dashboard/`](../dashboard/) is a single-file, self-contained HTML console
(`dashboard/helix_console.html`, no server, no build step, no network) that
replays the 2026-04-23 telemetry tier by tier: a fault ticks in on SENSE, the
rule engine's decision appears at DIAGNOSE, and the resulting zero-twist
command stream plays out at RECOVER, alongside the two STOP_AND_HOLD windows
and the cooldown timer that produced them. Every number on the page is read
out of `dashboard/assets/events.json` and `rate.json`, extracted from the
2026-04-23 bag, not hand-written. It also shows a bug rather than hiding it:
three RESUMEs in that run were rejected as `SUPPRESSED_COOLDOWN` because a
RESUME was checked against the cooldown of the STOP it was trying to clear.
That bag predates the fix; RESUME is now exempt from cooldown. Open it locally:

```bash
git clone https://github.com/yusufdxb/helix.git
open helix/dashboard/helix_console.html   # or double-click it
```

Details and data provenance: [`dashboard/README.md`](../dashboard/README.md).

## The question, and what was found

**Who may stop a robot when the monitoring itself may be wrong?** A monitor that stops too easily halts a healthy robot. One that dies or freezes can let a stop go.

**What was built.** HELIX watches a ROS 2 robot, decides by fixed rules whether it should hold still, and publishes a zero-velocity command until the fault reports stop. Navigation ranks below it, the operator's joystick above it. It repairs nothing itself.

**What was found:**

- **The monitor is wrong often enough to matter.** On an idle Unitree GO2, the whole chain ran on the robot's Jetson for 7 minutes and decided to stop 9 times, although no fault had been induced. The settings have been made less sensitive since. They now miss 61 of 62 sustained 10-sigma shifts added to recorded data.
- **A stop is only as alive as the node that sends it.** If the recovery node is killed or frozen during a stop, navigation drives again after about 0.5 s (12 of 12 software runs). Freezing only the node that measures topic rates can also release a stop while the sensor is still dead.
- **Not proven:** that a stop reaches the motors. On the robot, nothing subscribed to the command.

Do not rely on HELIX to stop a robot.

## Evidence on the robot

Unitree GO2, 2026. Most raw recordings are kept offline; the links lead to what is in the repository.

| Date | What ran | What was observed |
|---|---|---|
| 3 April | Detection on a PC beside the robot, 60 s | [4 fault reports](../results/helix_overhead_with_adapter.json) from a changing LiDAR rate; cause unknown |
| 15 April | Detection on the Jetson, 30 min | [No node died](../results/jetson_persistent_30min_v3.json) |
| 15 April | Fault injection, 12 min, robot lying with motors released | [1 of 3 faults detected](../results/ground_truth_injection.json): an injected error log, within about 2 s. A covered LiDAR and an unplugged microphone were missed |
| 17 April | Detection and adapters on the Jetson, 1 h | [No node died](GO2_HARDWARE_EVIDENCE.md); 151 fault reports with no fault induced |
| 23 April | The whole chain on the Jetson, 439 s, robot idle | [30 faults, 14 decisions, 3,064 zero commands](../dashboard/assets/events.json); [no subscriber](closed_loop_demo.md) |
| 6 October | Detection and adapters, 18 min, robot standing | [1 fault report](../hardware_eval_20261006/README.md) with no fault induced |

Shorter and failed sessions are in the [full record](GO2_HARDWARE_EVIDENCE.md). The April runs used a more sensitive detector threshold than the one shipped now.
