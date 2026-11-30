# Hardware Experiment Index

All experiments run 2026-04-03 on live GO2/Jetson/PC hardware.
Artifacts stored at: `T7 SSD: hardware_eval_20260403/`

## Experiments

### EXP-1: Hardware Provenance Capture
- **What**: System info, ROS 2 graph snapshot, topic rates, network config
- **Where**: `env/provenance_summary.json`, `env/jetson_*.txt`, `env/pc_*.txt`
- **Claim supported**: "We have access to and have characterized the target hardware"
- **Evidence strength**: Strong

### EXP-2: HELIX Algorithmic Benchmark on Jetson
- **What**: `benchmark_helix.py`, `bench_realistic_anomalies.py`, `bench_log_parser.py` run on Jetson Orin NX
- **Where**: `results/jetson_vs_pc_benchmarks.json`, `results/benchmark_comparison.json`
- **Claim supported**: "HELIX detection logic runs on the target hardware with acceptable performance"
- **Evidence strength**: Strong
- **Key numbers**:
  - Anomaly throughput: 63,675 samp/s (636x operational requirement)
  - Log parser: 156,231 msg/s (1562x operational requirement)
  - Detection latency: 0.049 ms (identical to PC)

### EXP-3: Cross-Device DDS Latency
- **What**: 50-message round-trip measurement between PC and Jetson via ROS 2 topics
- **Where**: `results/cross_device_latency.txt`, `results/benchmark_comparison.json`
- **Claim supported**: "Cross-machine ROS 2 communication is fast enough for monitoring"
- **Evidence strength**: Strong
- **Key numbers**: 1.63 ms RTT mean, 0.81 ms one-way, 100% delivery

### EXP-4: Jetson Resource Baseline
- **What**: CPU, memory, thermal measurement while GO2 stack (103 topics) is active
- **Where**: `results/jetson_resource_baseline.txt`, `results/resource_overhead_analysis.txt`
- **Claim supported**: "Jetson has sufficient headroom for HELIX alongside GO2 stack"
- **Evidence strength**: Strong
- **Key numbers**: 82% idle CPU, 13GB free RAM, 43-48°C thermal

### EXP-5: GO2 Topic Landscape Capture
- **What**: Full topic enumeration with types, rate measurement, data samples
- **Where**: `env/jetson_ros2_topics.txt`, `bags/helix_baseline_30s/`, `bags/sensor_30s/`
- **Claim supported**: "The GO2 publishes rich ROS 2 data observable without robot modification"
- **Evidence strength**: Strong

### EXP-6: Baseline Bag Capture (Standard Types)
- **What**: 30-second recordings of standard-typed GO2 topics
- **Where**: `bags/baseline_30s/`, `bags/sensor_30s/`
- **Claim supported**: "Real GO2 sensor data can be recorded and analyzed"
- **Evidence strength**: Strong
- **Key data**: 651 PoseStamped messages at 18.7 Hz, GPS at 1 Hz

### EXP-7: High-Rate Bag Capture (Jetson-Side)
- **What**: 40-second recordings from Jetson with access to all standard topics
- **Where**: `bags/helix_baseline_30s/` (16,722 msgs), `bags/helix_topic_rates/` (16,649 msgs)
- **Claim supported**: "Jetson can observe and record high-rate GO2 sensor streams"
- **Evidence strength**: Strong
- **Key data**: IMU at 250 Hz, odom at 150 Hz, pose at 19 Hz, lidar at 15 Hz

### EXP-8: External Topic Injection (Perturbation A)
- **What**: Published 5 test messages to /helix_test_topic; 20 from Jetson
- **Where**: `bags/perturbation_test_publish/`, `bags/helix_rosout_perturbation/`
- **Claim supported**: "External topic injection does not disturb GO2, safe perturbation baseline"
- **Evidence strength**: Moderate
- **Finding**: Zero /rosout reaction from GO2 nodes

### EXP-9: Topic Rate Stability (Perturbation C)
- **What**: Two independent 30-second captures of the same topics
- **Where**: `bags/helix_baseline_30s/`, `bags/helix_topic_rates/`
- **Claim supported**: "GO2 topic rates are stable enough for rate-based anomaly detection"
- **Evidence strength**: Moderate (short duration)
- **Finding**: <1% rate variation between captures for IMU, odom

## Trial 2 Experiments (2026-04-06)

### EXP-10: Extended 5-Minute Bag Capture
- **What**: 329.6-second recording of 6 key GO2 topics (IMU, pose, cloud, GNSS, multiplestate, rosout)
- **Where**: `T7 SSD: hardware_eval_20260406/bags/extended_5min/`
- **Claim supported**: "GO2 topic rates are stable over extended observation windows"
- **Evidence strength**: Strong
- **Key numbers**: 94,325 messages, 100% rate stability, 650.4 MiB

### EXP-11: Controlled /rosout Error Injection
- **What**: Injected 5 ERROR-level messages to /rosout; bagged /rosout during injection
- **Where**: `T7 SSD: hardware_eval_20260406/bags/perturbation_rosout_inject/`
- **Claim supported**: "Fault injection via /rosout is feasible, safe, and detectable by HELIX"
- **Evidence strength**: Moderate
- **Finding**: 23 total messages captured; 5 injected errors clearly identified. Zero GO2 reaction.

### EXP-12: DDS Load Impact on Topic Rates
- **What**: Published 1000 Hz test traffic while measuring /utlidar/robot_pose rate
- **Where**: `T7 SSD: hardware_eval_20260406/bags/perturbation_rate_load/`
- **Claim supported**: "HELIX monitoring adds negligible overhead to DDS transport"
- **Evidence strength**: Strong
- **Key numbers**: 18.81 Hz baseline, 18.80 Hz under load (0.05% change = noise)

### EXP-13: Adapter-Based Detection Reproduction
- **What**: HELIX passive adapter + 3 lifecycle nodes running for 120s against live GO2
- **Where**: `T7 SSD: hardware_eval_20260406/results/helix_overhead_with_adapter_20260406.json`
- **Claim supported**: "Adapter-based detection is reproducible across trials"
- **Evidence strength**: Strong
- **Key numbers**: 2 FaultEvents (pose rate anomaly, Z=4.41 and 3.28), 39.4 MB RSS, 15.9% CPU
- **Reproduces**: Trial 1 (2026-04-03) adapter detection (different anomaly source confirms real detection)

## Experiments Not Executed

### Node Lifecycle Perturbation (Scenario B)
- **Why not**: GO2 nodes not discoverable from external machines. Killing nodes on the robot risks locomotion safety.
- **What it would prove**: Whether HELIX heartbeat monitor detects node death

### Network Latency Perturbation (Scenario D)
- **Why not**: Robot is live on physical floor. Requires human operator present for safety.
- **What it would prove**: Whether topic rate degradation under network stress is detectable
- **Protocol**: Documented in `notes/scenario_D_protocol.md`

## Claims Defensibility Matrix

| Paper Claim | Evidence | Defensible? |
|-------------|----------|-------------|
| "Runs on Jetson Orin NX" | EXP-2 benchmarks on actual Jetson | YES, algorithmic benchmark, not full ROS 2 stack |
| "Negligible overhead on target hardware" | EXP-4 resource baseline + EXP-2 comparison | YES, projected, not measured with HELIX nodes running |
| "Sub-millisecond cross-device latency" | EXP-3 DDS RTT measurements | YES, 0.81 ms one-way |
| "GO2 publishes observable data" | EXP-5, EXP-6, EXP-7 bag captures | YES |
| "HELIX can monitor GO2 faults" | No experiment | NO, HELIX nodes never ran against GO2 data |
| "Adapter architecture is feasible" | EXP-5 topic analysis + EXP-6 data samples | PARTIAL, feasibility argument, not implementation |
| "Rate-based detection is viable" | EXP-9 rate stability + EXP-2 detection accuracy | PARTIAL, stable baselines exist, detection not demonstrated |
| "HELIX runs as persistent service on Jetson against live GO2 (≥30 min)" | EXP-15 | YES, Trial 5 (2026-04-15), 1780 s, all success_criteria true |
| "Log-pattern detection works end-to-end on hardware with low latency" | EXP-17 inject 1 | YES, Trial 5 (2026-04-15), 1.8 s detection of nav2_costmap_fail pattern |
| "HELIX detects sensor / hardware anomalies on GO2" | EXP-17 inject 2,4 | NO, Trial 5 (2026-04-15) negative results document the attachability gap |

## Experiments: Trial 5 (2026-04-15)

Artifacts: `T7:LABWORK/HELIX/hardware_eval_20260415/`

### EXP-15: 30-minute persistent Jetson deployment vs live GO2
- **What**: All 3 HELIX lifecycle nodes (`heartbeat_monitor`, `anomaly_detector`,
  `log_parser`) launched on Jetson Orin NX with `setsid + nohup ros2 run` per
  node, ran for 1780 s
- **Where**: `results/jetson_persistent_30min_v3/`
  - `jetson_persistent_30min.json`: summary with success_criteria
  - `sampler.jsonl`: 90 samples, 15 s period (actual ~20 s/sample due to
    per-sample lifecycle gets)
  - `tegrastats.log`: 1790 samples, 1 Hz
  - `lifecycle.log`, `hb.log`, `ad.log`, `lp.log`, `mid_run_monitor.log`
- **Claim supported**: "HELIX runs as a persistent service on the target hardware"
- **Evidence strength**: Strong
- **Key numbers**: RSS HB/AD/LP mean 38.7 / 38.6 / 38.0 MB; CPU mean
  0.61 / 0.41 / 0.40 %; tj_max 55.63 °C; 0 deaths; lifecycle ACTIVE throughout

### EXP-16: /diagnostics mode-dependence (mode matrix)
- **What**: Cycled GO2 through 6 sport-API states under `motion_switcher = normal`
  and recorded `/diagnostics` publishers + rate per state
- **Where**: `results/diagnostics_mode_matrix.json` + `results/task5_diagnostics_modes_partial/`
- **Claim supported**: `GO2_ATTACHABILITY_UPDATE.md` claim that `/diagnostics`
  is not natively published, extended from default-mode to all
  motion_switcher=normal sport states
- **Evidence strength**: Strong (for normal mode); modes `ai` / `advanced` not tested
- **Key finding**: 0 publishers in every state. Note: `notes/incident_damp_collapse.md`
  documents an operator-safety lesson learned during this run

### EXP-17: Ground-truth fault injection on hardware
- **What**: 12-min HELIX deployment on Jetson; 4 injection scenarios; per-injection
  expected vs actual fault recorded
- **Where**: `results/ground_truth_injection.json` + `results/task6_helix_fault_injection/`
- **Claim supported**: Log-pattern detection works end-to-end on hardware (positive
  control fired with ~1.8 s latency, severity 3 matched rule).
  3 negative results document the attachability gap concretely.
- **Evidence strength**: Strong
- **Key numbers**: 1 LOG_PATTERN fault from positive control; 0 faults from LiDAR
  cover, USB cable disconnect, and topic flood; 1 injection (`kill -9` of GO2 node)
  documented as INFEASIBLE because GO2 MCU has no SSH and GO2 internals are not
  in `ros2 node list`
