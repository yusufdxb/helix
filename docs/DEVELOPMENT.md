# Development

Build, test, architecture and roadmap detail moved from the front-page README. Test details: [../TESTING.md](../TESTING.md). Architecture detail: [../ARCHITECTURE.md](../ARCHITECTURE.md).

## Background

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
downstream subscriber. [`docs/comparison.md`](comparison.md) is
the plain-language version of this paragraph: it compares HELIX against
`diagnostic_updater`, `software_watchdogs`, `system_modes`, Nav2 recovery, and
`twist_mux`, and says plainly where HELIX duplicates each one.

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

Full detail: [ARCHITECTURE.md](../ARCHITECTURE.md). Design notes for the C++ port:
[`docs/CPP_PORT_DESIGN_ANOMALY_DETECTOR.md`](CPP_PORT_DESIGN_ANOMALY_DETECTOR.md).

## Build and run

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
ros2 run helix_bringup helix_fault_injector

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

[`docs/comparison.md`](comparison.md) is a package-by-package comparison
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

- **`helix_msgs`**. Language: msg; Tier: shared; Contents: `FaultEvent`, `RecoveryHint`, `RecoveryAction`, `GetContext` srv
- **`helix_core`**. Language: Python; Tier: Sense; Contents: `anomaly_detector`, `heartbeat_monitor`, `log_parser` (reference implementation)
- **`helix_sensing_cpp`**. Language: C++; Tier: Sense; Contents: C++ port of `anomaly_detector` (RollingStats kernel + LifecycleNode component). Launch-gated; Python stays default until hardware parity is re-confirmed.
- **`helix_adapter`**. Language: Python; Tier: Sense; Contents: Lifecycle nodes bridging robot-specific telemetry (topic-rate monitor, JSON state parser, pose drift) to `/helix/metrics`
- **`helix_diagnosis`**. Language: Python; Tier: Context, Diagnose; Contents: `context_buffer` (rosout ring + metric/health snapshot), `diagnosis_node` (IDLE / STOP_AND_HOLD state machine), pure-function `rules`
- **`helix_recovery`**. Language: Python; Tier: Recover; Contents: `recovery_node` with `SafetyEnvelope` (enable, cooldown, allowlist). Only publisher of `cmd_vel`.
- **`helix_explanation`**. Language: Python; Tier: Explain; Contents: `llm_explainer` and `llm_client`: llama-server sidecar client, `response_format: json_schema`, ThreadPoolExecutor, deterministic fallback. Advisory only.
- **`helix_bringup`**. Language: Python; Tier: Ops; Contents: Launch files, YAML config, `helix_fault_injector` (module `fault_injector`)

## Testing

Unit tests exercise the `helix_core` nodes via `rclpy` in isolation. ROS 2
Humble is required.

```bash
cd ~/helix_ws
source /opt/ros/humble/setup.bash
colcon test --packages-select helix_core
colcon test-result --verbose
```

Full details: [TESTING.md](../TESTING.md).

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
   [`docs/LLAMA_SERVER_JETSON_SETUP.md`](LLAMA_SERVER_JETSON_SETUP.md).

## Author

**Yusuf Guenena**, M.S. Robotics Engineering, Wayne State University. [linkedin.com/in/yusuf-guenena](https://linkedin.com/in/yusuf-guenena) · [github.com/yusufdxb](https://github.com/yusufdxb)

## Raw recordings

Raw robot recordings do not go in this repository: commit derived metrics
instead. CI rejects `.db3`, `.mcap` and `.bag` files, renamed or compressed
ones, and files over 3 MiB, in every commit of a push or pull request. To run
the same check before each commit:

```bash
make install-hooks
```

## How it works, in brief

```mermaid
flowchart TB
    G["Robot topics and logs"] --> S["<b>Detect</b><br/>heartbeats, metrics, error logs"]
    S -->|fault| D["<b>Diagnose</b><br/>four fixed rules"]
    D -->|stop or resume| R["<b>Hold and recover</b><br/>zero velocity at 20 Hz"]
    O["<b>Operator</b>"] -->|switches on| R
    R -->|priority 100| M["twist_mux"]
    N["Navigation"] -->|priority 50| M
    O -->|joystick, priority 200| M
    M -.->|not verified on a robot| B["Robot driver and motors"]
```

- **Detect.** Three nodes watch heartbeats, numeric metrics and error logs. Adapters turn robot topics into metrics. What no adapter covers is invisible.
- **Diagnose.** A LiDAR-unit rate fault or a critical log message asks for a stop. A crashed node is only logged.
- **Hold.** The recovery node checks an allowlist and a cooldown, logs every decision, and sends zero velocity until the hold ends.
- **Recover.** After 3 s without a new fault, the hold is released automatically. HELIX does not restart or repair anything.
- **The operator** switches the recovery node on (it is off by default), can override a hold with the joystick, finds and fixes the cause, and keeps an independent way to stop the robot.

An optional local language model can describe faults in plain words. It has no path to the commands and is off by default. More in [ARCHITECTURE.md](../ARCHITECTURE.md).

## Reproduce, in brief

Without ROS:

```bash
git clone https://github.com/yusufdxb/helix.git && cd helix
pip install "pytest<8" pytest-timeout pyyaml
python3 -m pytest tests --ignore=tests/sim_integration
```

With ROS 2 Humble:

```bash
mkdir -p ~/helix_ws/src && cd ~/helix_ws/src
git clone https://github.com/yusufdxb/helix.git && cd ..
source /opt/ros/humble/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch helix_bringup helix_sensing.launch.py    # detection
ros2 run helix_bringup helix_fault_injector          # test faults, second terminal
```

The commands for the stop-path and clock-step results are at the end of [docs/STOP_CHAIN.md](STOP_CHAIN.md).
