# HELIX

[![CI](https://github.com/yusufdxb/helix/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/yusufdxb/helix/actions/workflows/ci.yml)
[![ROS 2 Humble](https://img.shields.io/badge/ROS2-Humble-blue)](https://docs.ros.org/en/humble/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-blue)](https://en.cppreference.com/w/cpp/17)
[![Python 3.10](https://img.shields.io/badge/Python-3.10-blue)](https://python.org)
[![License: MIT](https://img.shields.io/badge/License-MIT-green)](LICENSE)

A fault-supervision and motion-arbitration layer for ROS 2 robots: detect a fault, decide whether it is stop-worthy, and hold velocity through an authoritative arbiter. Run on a live Unitree GO2 with a Jetson Orin NX companion computer.

**An injected error-log fault on the live GO2 stack, detected in about 1.8 s.**

One controlled /rosout error-log injection, sensing tier only, in a 12-minute run in one on-robot trial on the GO2's Jetson Orin NX beside the live stack. Two physical faults in the same run, a covered LiDAR and an unplugged microphone, were not detected. Native C++ stop-command trials reached the live GO2 controller (277 StopMove acks with code 0), while a stop from sustained walking remains unverified.

<p align="center">
  <a href="https://youtu.be/PbKXB91-NSY">
    <img src="https://img.youtube.com/vi/PbKXB91-NSY/maxresdefault.jpg" width="700" alt="HELIX demo: detect, decide, and publish a recovery command on a live GO2">
  </a>
</p>

## What it does

- Senses faults from heartbeats, metric anomalies and error-log patterns (Python reference and C++ native runtime).
- Supervises fault state with bounded hold/release rules (`helix_diagnosis` + `helix_recovery` in Python; single deterministic `helix_supervisor_cpp` state machine in C++).
- Holds motion through `helix_arbiter` / `helix_arbiter_cpp` (sole `/cmd_vel` publisher) and `helix_go2_sport_sink` (`StopMove` 1003 / `Move` 1008 only), with protective latching across supervisor restarts in the native profile.
- Explains faults with an optional local language model sidecar (advisory). An offline converter turns Policy Health Monitor status messages into advisory fault records that can never cause a stop (`helix_diagnosis/phm_bridge.py`).

## Results

| Measure | Value | Basis |
|---|---|---|
| Injected error-log fault to detection | about 1.8 s | One on-robot trial |
| Faults, recovery hints, audited actions | 30, 14, 14 | Idle GO2, software path (Trial 8) |
| Zero-twist commands published | 3,064 | Idle GO2, no subscriber (Trial 8) |
| Sustained 10-sigma steps, shipped config | 1 of 62 | Synthetic faults, recorded telemetry |
| Native frozen-baseline detector (held-out) | 0 stop false alarms; 941/941 onsets; 0 false clears | Synthetic onsets on 0.567 h of held-out GO2 recordings (4 captures) |
| C++ anomaly detector port (cross-session) | 42.51 to 19.81 MB (-53.4%), -63.8% CPU | Orin; 30-min C++ vs Python Trial 7 plateau |
| Native 6-process C++ stack vs 13-process Python | 7.35% CPU / 91.5 MB vs 79.08% / 587.4 MB | Orin; 10-min lying vs 30-min baseline |

## Quick start

```bash
mkdir -p ~/helix_ws/src && cd ~/helix_ws/src
git clone https://github.com/yusufdxb/helix.git
cd ~/helix_ws && source /opt/ros/humble/setup.bash
colcon build --symlink-install && source install/setup.bash
ros2 launch helix_bringup helix_sensing.launch.py   # Python sensing stack
ros2 launch helix_bringup helix_native.launch.py    # native C++ runtime (dry_run default)
ros2 run helix_bringup helix_fault_injector         # second terminal
```

`helix_native.launch.py` defaults to `sink_mode:=dry_run` and `actuation_enabled:=false`. More commands, including detector evaluation and offline replay, are in [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md) and [docs/NATIVE_RUNTIME.md](docs/NATIVE_RUNTIME.md).

## Architecture

Two runtime profiles share the same fault/hold contract, plus an advisory sidecar:

- **Python reference profile**: `helix_core` + `helix_adapter` (Sense), `helix_diagnosis` (Context & Rules R1-R4), `helix_recovery` (SafetyEnvelope publishing `/helix/hold`), `helix_arbiter` (sole `/cmd_vel` publisher).
- **Native C++ profile (`helix_native.launch.py`)**: `helix_sensing_cpp` (rate monitor, frozen-baseline anomaly detector, log parser), `helix_supervisor_cpp` (single deterministic fault/hold state machine with explicit clearance and acks), `helix_arbiter_cpp`, `helix_go2_sink_cpp`.
- **Advisory sidecar**: `helix_explanation` reads `/helix/faults` (off the safety path).

Details: [ARCHITECTURE.md](ARCHITECTURE.md), [docs/NATIVE_RUNTIME.md](docs/NATIVE_RUNTIME.md), and [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md).

## Validation

| Component | Evidence | Environment |
|---|---|---|
| Sense (Python & C++ port) | Eight bounded on-robot trials + 10-min native Orin run | GO2; PC and Jetson Orin NX |
| Detector (native `AnomalyCore`) | Selected on 1.057 h DEV; passed 0.216 h and 0.351 h held-out (0 stop false alarms, 0 false clears) | Offline replay on real GO2 streams + synthetic onsets |
| Supervise & Arbitrate (native) | 33 core tests, 11 process tests, fake-GO2 SIGKILL/latch campaigns, live GO2 StopMove acks | Simulation + bounded GO2 controller trials |
| Diagnose & Recover (Python) | 14 of 14 hints ruled and audited (Trial 8) | GO2 graph, software path |
| Explain | 26 unit tests (`llm_enabled:=false` default) | Unit tests |

## Limitations

- The covered LiDAR and unplugged microphone in Trial 5 were not detected: HELIX only sees signals explicitly bridged into it.
- Stopping a *walking* GO2 is not verified: at the sink's 0.25 m/s limit the stock gait did not sustain walking, and no physical sensor fault has been tested end to end with the armed native stack.
- Unresolved sink-crash boundary: if the sink process dies, no surviving process sends `StopMove`, and the physical controller's silence behavior is unmeasured.
- The shipped Python detector defaults (`z=4.0, W=60`) self-mask sustained faults; the proposed `3.5/120` point failed held-out testing on October captures; the native frozen-baseline profile passes both held-out sets (0.567 h), which still allows up to about 5.3 stop false alarms per hour (95 % bound). One held-out capture includes a few minutes of operator-driven motion.

## Documentation

- [docs/NATIVE_RUNTIME.md](docs/NATIVE_RUNTIME.md) & [docs/EVIDENCE_AUDIT.md](docs/EVIDENCE_AUDIT.md): native C++ runtime, stop trials, and hardware evidence audit.
- [docs/DETECTOR_EVAL.md](docs/DETECTOR_EVAL.md): DEV vs held-out detector evaluation and anti-self-masking fixes.
- [docs/RESULTS.md](docs/RESULTS.md), [docs/VALIDATION.md](docs/VALIDATION.md), [docs/DEVELOPMENT.md](docs/DEVELOPMENT.md): hardware trials, benchmarks, build and test guides.
- [docs/LIMITATIONS.md](docs/LIMITATIONS.md), [docs/comparison.md](docs/comparison.md), [docs/GO2_HARDWARE_EVIDENCE.md](docs/GO2_HARDWARE_EVIDENCE.md): limits, ecosystem comparison, raw evidence.

MIT license, see [LICENSE](LICENSE). Maintainer: Yusuf Guenena.
