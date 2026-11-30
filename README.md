# HELIX

> A recovery plane for ROS 2 robots: detect a fault, decide what to do about it,
> gate the actuation that follows. Validated across eight bounded on-robot trials
> (2026-04-03 to 2026-04-23) on a live Unitree GO2 with a Jetson Orin NX
> companion computer.

<p align="center">
  <a href="https://youtu.be/PbKXB91-NSY">
    <img src="https://img.youtube.com/vi/PbKXB91-NSY/maxresdefault.jpg" width="760" alt="HELIX demo: detect, decide, and publish a recovery command on a live GO2">
  </a>
</p>

[![CI](https://github.com/yusufdxb/helix/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/yusufdxb/helix/actions/workflows/ci.yml)
[![ROS 2 Humble](https://img.shields.io/badge/ROS2-Humble-blue)](https://docs.ros.org/en/humble/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue)](https://en.cppreference.com/w/cpp/17)
[![Python 3.10](https://img.shields.io/badge/Python-3.10-blue)](https://python.org)
[![License: MIT](https://img.shields.io/badge/License-MIT-green)](LICENSE)

---

## What this is

Most ROS 2 stacks have no single place that owns "a fault happened, now what."
Diagnostics get reported, watchdogs catch dead nodes, navigation has its own
recovery behaviors, and a mux arbitrates whose `/cmd_vel` wins, but nothing
closes the loop from detection through a policy decision to a gated actuation
as one system with one safety envelope. HELIX is that loop: four ROS 2
lifecycle tiers, SENSE to CONTEXT to DIAGNOSE to RECOVER, where RECOVER is the
only publisher of `/helix/cmd_vel` and is gated by an enable flag, a 5 s
per-fault cooldown, and an action allowlist. It has been run on a live GO2
across eight bounded on-robot trials, and end to end in software in the most recent
(2026-04-23), a 439 s idle run that produced 30 detected faults, 14 recovery hints, 14 audited
recovery actions, and 3,064 zero-twist commands published on a topic with no
downstream subscriber. [`docs/comparison.md`](docs/comparison.md) is
the plain-language version of this paragraph: it compares HELIX against
`diagnostic_updater`, `software_watchdogs`, `system_modes`, Nav2 recovery, and
`twist_mux`, and says plainly where HELIX duplicates each one.

## Validation

| Component | Evidence | Environment |
|---|---|---|
| Closed loop, SENSE to RECOVER | A fault enters at SENSE, a rule in DIAGNOSE (R1 to R4) turns it into a `RecoveryHint`, and RECOVER emits an audited, allowlisted, cooldown-gated action. The 2026-04-23 trial reproduced this 14 times with no allowlist or cooldown violation (14/14 hints correctly ruled). | Live GO2 graph, Jetson Orin NX; software path up to the published recovery command |
| Recovery command output | 14 hints consumed, 14 audited actions, 3,064 zero-twist commands published on `/helix/cmd_vel` (0 downstream subscribers on that topic in the 2026-04-23 trial); STOP_AND_HOLD was therefore a void publish. | Live GO2 graph, Jetson Orin NX |
| `twist_mux` fallback for STOP_AND_HOLD | The source routes the command through a `twist_mux` fallback (`helix_closedloop.launch.py`); the path stops a moving robot in simulation ([`docs/sim_launch_recipe.md`](docs/sim_launch_recipe.md)); the recover path has not run on the GO2, and physical recovery on the GO2 is not demonstrated. | Simulation, unit tests |
| CONTEXT tier fix | `ContextBuffer` crashed roughly 1 s after activation in every earlier on-robot trial, on an `rclpy` detail (`DiagnosticStatus.level` arrives as a one-byte `bytes` object; `int()` on it raises `ValueError`), so earlier trial results ran without a live context snapshot. The fix is a two-line type check (`src/helix_diagnosis/helix_diagnosis/context_buffer.py`), covered by tests that pin both the `bytes` and `int` forms. Re-confirmation on a live GO2 is open. | Unit tests |
| False-positive rate at idle | On an idle, stationary GO2, the 2026-04-23 trial produced 9 STOP_AND_HOLD events in seven minutes. This is the false-positive rate to assume until the detector work below lands in the shipped config. | Live GO2 graph |
| Sense (`helix_core`, `helix_adapter`) | Stable. Hardware-validated across 8 bounded GO2 and Jetson on-robot trials (2026-04-03 to 2026-04-23). Detector operating point measured post hoc, see below; shipped config unchanged. | Live GO2, Jetson Orin NX |
| Sense, C++ port (`helix_sensing_cpp`) | Work in progress. 30-min parity run vs the Python 2026-04-17 plateau: RSS 42.51 MB to 19.81 MB (-53.4%), CPU 2.21% to 0.80% (-63.8%); the 46.6% RSS ratio missed the 30% design-doc target. Cross-trial, not a controlled A/B ([`docs/cpp_parity_summary.md`](docs/cpp_parity_summary.md)). Launch-gated (`use_cpp_anomaly=false`). | Jetson Orin NX on the live GO2 |
| Diagnose (`helix_diagnosis`) | Work in progress. Closed loop validated in software on a live GO2 in the 2026-04-23 trial, 14/14 hints correctly ruled. | Live GO2 graph, Jetson Orin NX |
| Recover (`helix_recovery`) | Work in progress. Validated in software in the 2026-04-23 trial: 14 hints consumed, allowlist and cooldown audited, 3,064 zero-twist commands published. `/helix/cmd_vel` had 0 downstream subscribers, so STOP_AND_HOLD was a void publish; the `twist_mux` fallback is validated in unit tests and simulation only. | Live GO2 graph, simulation, unit tests |
| Explain (`helix_explanation`) | Work in progress. 26 unit tests green. Ships `llm_enabled=false`. Jetson `llama-server` deployment is on the Roadmap. | Unit tests |

## The runtime console

[`dashboard/`](dashboard/) is a single-file, self-contained HTML console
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

Details and data provenance: [`dashboard/README.md`](dashboard/README.md).

## The detector is blind, not twitchy

The main result in this repo is not that the closed loop works,
it is what [`analysis/`](analysis/) found when it finally measured the shipped
anomaly detector instead of tuning it by feel. At `zscore_threshold: 4.0`,
`window_size: 60` (the shipped config), replaying 62 synthetic fault
injections onto real idle GO2 telemetry:

| Fault model | Shipped (thr 4.0, W 60) | Proposed (thr 3.5, W 120) |
|---|---|---|
| Topic death | 62 / 62 | 62 / 62 |
| 10-sigma sustained step | 1 / 62 | 60 / 62 |
| 50 percent rate collapse | 0 / 62 | 62 / 62 |

Both operating points measure 0.0 false alarms per hour on 901.5 s of real
idle telemetry (a later loaded standing capture did not confirm this for the
proposed point: 4 `rate_hz/gnss` false faults, see
[`analysis/README.md`](analysis/README.md) section 7), and both hold the same 2.5 s median detection latency. The
mechanism is self-masking: the z-score is scored against a rolling window that
the sustained fault itself is filling, so the score decays back below
threshold at roughly the same instant `min_anomaly_duration_s` first permits
an emission to fire. `window_size` was the parameter that controlled this and
it had never been swept before this analysis.

<p align="center">
  <img src="analysis/results/helix_operating_point.png" width="820" alt="HELIX anomaly detector measured operating point: false-alarm rate on real idle telemetry vs synthetic detection rate, across 570 swept configurations">
</p>

<p align="center">
  <img src="analysis/results/helix_selfmasking.png" width="600" alt="Why the shipped detector self-masks: the z-score decays below threshold as the sustained fault fills its own rolling window">
</p>

This is a measurement on recorded GO2 telemetry with synthetic injected faults, not a shipped change: the deployed config is unchanged until a hardware confirmation run. Read
[`analysis/README.md`](analysis/README.md) before quoting any number above.
It reports that these idle baselines are roughly 6x quieter than the
2026-04-23 trial (so the false-alarm figures are a lower bound) and that
`rate_hz/utlidar_robot_odom`, the metric responsible for 5 of that trial's
9 real stops, appears in no idle capture analyzed.

## Architecture

```mermaid
graph LR
    GRAPH(["monitored ROS 2 graph"])
    SENSE["<b>SENSE</b><br/>helix_core<br/>helix_sensing_cpp (port)<br/>helix_adapter"]
    DIAGNOSE["<b>DIAGNOSE</b><br/>helix_diagnosis<br/>(rules R1-R4)"]
    RECOVER["<b>RECOVER</b><br/>helix_recovery<br/>(allowlist +<br/>safety env.)"]
    EXPLAIN["<b>EXPLAIN</b><br/>helix_explanation<br/>(local LLM,<br/>advisory)"]
    CMDVEL(["/cmd_vel + lifecycle"])

    GRAPH --> SENSE
    SENSE -- "/helix/faults" --> DIAGNOSE
    DIAGNOSE -- "/helix/recovery_hints" --> RECOVER
    RECOVER --> CMDVEL
    SENSE -- "/helix/faults" --> EXPLAIN

    classDef tier fill:#1f2937,stroke:#60a5fa,stroke-width:2px,color:#f9fafb;
    classDef io fill:#374151,stroke:#9ca3af,color:#f9fafb;
    class SENSE,DIAGNOSE,RECOVER,EXPLAIN tier;
    class GRAPH,CMDVEL io;
```

Full detail: [ARCHITECTURE.md](ARCHITECTURE.md). Design notes for the C++ port:
[`docs/CPP_PORT_DESIGN_ANOMALY_DETECTOR.md`](docs/CPP_PORT_DESIGN_ANOMALY_DETECTOR.md).

## Quick Start

### Build

```bash
mkdir -p ~/helix_ws/src
cd ~/helix_ws/src
git clone https://github.com/yusufdxb/helix.git
cd ~/helix_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Run

```bash
# launch the sensing stack
ros2 launch helix_bringup helix_sensing.launch.py

# inject faults (separate terminal)
ros2 run helix_bringup fault_injector

# standalone benchmarks (no ROS 2 required)
python3 benchmark_helix.py
```

### Reproduce the detector analysis (no ROS 2 required)

```bash
python3 analysis/extract_telemetry.py
python3 analysis/sweep.py          # about 70 s
python3 analysis/idle_margin.py
python3 analysis/plot.py
python3 -m pytest tests/test_detector_sweep.py -q
```

## Positioning against the ROS 2 ecosystem

[`docs/comparison.md`](docs/comparison.md) is a package-by-package comparison
against `diagnostic_updater` / `diagnostic_aggregator`, `ros-safety/software_watchdogs`,
`system_modes`, Nav2 recovery behaviors, and `twist_mux`. It names the parts of
HELIX that plainly duplicate existing, better-maintained packages (its node
health topic re-does what `diagnostic_aggregator` already does; its original
heartbeat mechanism was a slower, chattier reimplementation of a DDS
liveliness lease), states where the closed-loop gap actually holds up, and
recommends against defaulting to the newer DDS-liveliness detection path
before it. The self-criticism is there because a repo that cannot say what it
duplicates cannot be trusted about what it does not.

Last stable release without the closed-loop stack:
[`v0.2.1`](https://github.com/yusufdxb/helix/releases/tag/v0.2.1). Current
closed-loop work is tagged
[`v0.3.0-wip-self-healing`](https://github.com/yusufdxb/helix/releases/tag/v0.3.0-wip-self-healing).

## Packages

| Package | Language | Tier | Contents |
|---|---|---|---|
| `helix_msgs` | msg | shared | `FaultEvent`, `RecoveryHint`, `RecoveryAction`, `GetContext` srv |
| `helix_core` | Python | Sense | `anomaly_detector`, `heartbeat_monitor`, `log_parser` (reference implementation) |
| `helix_sensing_cpp` | C++ | Sense | C++ port of `anomaly_detector` (RollingStats kernel + LifecycleNode component). Launch-gated; Python stays default until hardware parity is re-confirmed. |
| `helix_adapter` | Python | Sense | Lifecycle nodes bridging robot-specific telemetry (topic-rate monitor, JSON state parser, pose drift) to `/helix/metrics` |
| `helix_diagnosis` | Python | Context, Diagnose | `context_buffer` (rosout ring + metric/health snapshot), `diagnosis_node` (IDLE / STOP_AND_HOLD state machine), pure-function `rules` |
| `helix_recovery` | Python | Recover | `recovery_node` with `SafetyEnvelope` (enable, cooldown, allowlist). Only publisher of `cmd_vel`. |
| `helix_explanation` | Python | Explain | `llm_explainer` and `llm_client`: llama-server sidecar client, `response_format: json_schema`, ThreadPoolExecutor, deterministic fallback. Advisory only. |
| `helix_bringup` | Python | Ops | Launch files, YAML config, `fault_injector` |

## Evaluation

Six benchmarks evaluate the sensing components.

| Benchmark | Key Result | ROS 2? |
|-----------|-----------|--------|
| Algorithmic throughput | ~81K samples/sec (PC i7-7700), ~64K (Jetson Orin NX) | No |
| End-to-end ROS 2 latency | 1.16 ms mean (p95: 1.24 ms) | Yes |
| Realistic anomaly detection | 96.5% TPR at 0% FPR with marginal anomalies at the benchmark Z=3.0 (the shipped Z=4.0 gives 8.0% TPR on the same scenario); 0% TPR for 3-sigma in Laplace noise at Z=3.0 | No |
| Log parser accuracy | 22/22 correct; ~777K msg/sec (PC), ~156K (Jetson Orin NX) | No |
| GO2 attachability | 1/4 HELIX inputs natively available; 54 topics adaptable | No |
| Adapter-based detection | 4 real FaultEvents from a live GO2 LiDAR rate anomaly | Yes |

Full results, methodology, and caveats: [RESULTS.md](RESULTS.md). Known
limitations: [`docs/LIMITATIONS.md`](docs/LIMITATIONS.md).

## Testing

Unit tests exercise the `helix_core` nodes via `rclpy` in isolation. ROS 2
Humble is required.

```bash
cd ~/helix_ws
source /opt/ros/humble/setup.bash
colcon test --packages-select helix_core
colcon test-result --verbose
```

Full details: [TESTING.md](TESTING.md).

## Hardware Validation

Target platform: Unitree GO2 quadruped with an NVIDIA Jetson Orin NX 16 GB
companion computer. The sensing and recovery logic is platform-independent;
adapter nodes isolate the robot-specific telemetry.

Eight on-robot trials (2026-04-03 to 2026-04-23):

| Date | Trial | Setup | Result | Evidence |
|---|---|---|---|---|
| 2026-04-03 | 1 | PC observing the live GO2 graph with a passive adapter | Real `FaultEvent` detection from LiDAR rate anomalies on the GO2 via the adapter (4 events) | [`docs/GO2_HARDWARE_EVIDENCE.md`](docs/GO2_HARDWARE_EVIDENCE.md) |
| 2026-04-06 | 2 | Same setup, 3 days later; algorithmic benchmarks on the Jetson Orin NX | Detection reproduced (2 new events); Jetson benchmarks reproduced within 1% of Trial 1 (62-64K samples/sec across Trials 1 and 7) | [`docs/HARDWARE_EXPERIMENT_INDEX.md`](docs/HARDWARE_EXPERIMENT_INDEX.md) |
| 2026-04-15 | 5 | HELIX lifecycle nodes running persistently on the Jetson alongside the live GO2 stack | 30-minute persistent deployment with all success criteria green; ground-truth fault injection with ~1.8 s end-to-end detection latency | [`docs/GO2_HARDWARE_EVIDENCE.md`](docs/GO2_HARDWARE_EVIDENCE.md) |
| 2026-04-17 | 7 | 1-hour run on the Jetson | RSS plateau, refuting earlier leak concerns; IMU-excluded overhead: 6-node sum from 47.6% to 5.86% core CPU (-88%) | [`docs/GO2_HARDWARE_EVIDENCE.md`](docs/GO2_HARDWARE_EVIDENCE.md) |
| 2026-04-23 | 8 | Full SENSE to RECOVER stack on the Jetson, live GO2, idle robot | Closed loop in software: 30 faults leading to 14 recovery hints (R1 STOP_AND_HOLD and R2 RESUME) leading to 14 audited actions (allowlist and cooldown), 3,064 zero-twist commands (no downstream subscriber), 9 STOP_AND_HOLD events in 7m19s | [`docs/closed_loop_demo.md`](docs/closed_loop_demo.md) |
| 2026-04-23 | 8 | 30-min C++ anomaly-detector parity run | RSS 42.51 MB to 19.81 MB (-53.4%) and CPU 2.21% to 0.80% (-63.8%) vs the Python 2026-04-17 plateau (RSS ratio 46.6%, against the 30% design target) | [`docs/cpp_parity_summary.md`](docs/cpp_parity_summary.md) |

Trial 4 (2026-04-14) and Trial 6 (2026-04-16) are recorded in the evidence document.

Full evidence, scope, and limitations: [`docs/GO2_HARDWARE_EVIDENCE.md`](docs/GO2_HARDWARE_EVIDENCE.md).

## Roadmap

1. **Close the recovery loop on the robot.** `/helix/cmd_vel` is wired
   through a `twist_mux` fallback in source and stops a moving robot in
   simulation; the goal is a GO2 run in which STOP_AND_HOLD reaches the robot.
2. **Ship the measured detector operating point.** The shipped
   `zscore_threshold: 4.0, window_size: 60` detects 1/62 synthetic sustained 10-sigma
   steps; `analysis/`'s proposed `3.5 / 120` detects 60/62 in the same synthetic test and is unconfirmed on recorded captures. The goal is to make
   it the default after a GO2 confirmation run, particularly on
   `rate_hz/utlidar_robot_odom`, which is unmeasured on idle data.
3. **C/C++ on the hot paths and a local LLM.** Extend the C++ port (the
   anomaly detector has landed) to the heartbeat monitor, log parser, and
   adapter rate-monitor, targeting under 30% of the Python RSS baseline. Add
   Qwen2.5-1.5B-Instruct Q4_K_M via a llama-server sidecar on the Jetson
   (~1.5 to 1.7 GB RSS), schema-constrained JSON output, advisory only; see
   [`docs/LLAMA_SERVER_JETSON_SETUP.md`](docs/LLAMA_SERVER_JETSON_SETUP.md).

## Author

**Yusuf Guenena**
M.S. Robotics Engineering, Wayne State University
[linkedin.com/in/yusuf-guenena](https://linkedin.com/in/yusuf-guenena) &middot; [github.com/yusufdxb](https://github.com/yusufdxb)

## License

MIT. See [LICENSE](LICENSE).
