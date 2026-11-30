# GO2 Hardware Evidence Summary

Evidence collected across seven on-robot trials (2026-04-03, 04-06, 04-14, 04-15, 04-16 Phase 1, 04-16 Phase 2, 04-17 Phase 3) on a live Unitree GO2 quadruped, Jetson Orin NX companion, and development PC. Artifacts stored on T7 SSD at `hardware_eval_20260403/`, `hardware_eval_20260406/`, `hardware_eval_20260414/`, `hardware_eval_20260415/`, and `hardware_eval_20260416/` (the last of which covers Phase 1, Phase 2, and Phase 3 in nested `jetson_live_copy_phase{1,2,3}/` dirs).

**Trial 1 (2026-04-03):** HELIX ROS 2 nodes ran on the live GO2 graph for the first time. A passive adapter bridging GO2 topic rates to `/helix/metrics` enabled the anomaly detector to emit 4 FaultEvents from a LiDAR rate fluctuation (unconfirmed as fault). `/diagnostics` was observed once with a `twist_mux` publisher present.

**Trial 2 (2026-04-06):** Reproducibility validation after a 3-day gap. All Jetson benchmarks reproduced within 1% of Trial 1 (2026-04-03) values. Adapter detection reproduced with 2 new FaultEvents from a `/utlidar/robot_pose` rate anomaly (peak Z-score 4.41), a different source than Trial 1's LiDAR fluctuation, consistent with HELIX reacting to real rate variation rather than a fixed artifact. An extended 5-minute bag capture collected ~104K messages with 100% in-window rate stability. Cross-trial topic rate stability was strong (CV < 0.001 across the 3-day gap). A 1000 Hz DDS load test showed a 0.05% change in `/utlidar/robot_pose` rate (within measurement noise). `/diagnostics` was NOT observed in Trial 2 (2026-04-06).

**Resolved /diagnostics status (Trial 5, 2026-04-15, see §9):** Across 6 sport-API states under `motion_switcher = normal`, `/diagnostics` had zero publishers (`ros2 topic info` returned `Unknown topic`). The Trial 1 (2026-04-03) observation of `twist_mux` publishing `/diagnostics` is therefore **not reproducible** under default operating conditions and is treated as superseded. Native HELIX input coverage on the GO2 should be reported as **1/4** (`/rosout` only); the `2/4` figure that appears in earlier sections refers to the unreproduced Trial 1 (2026-04-03) reading and is preserved verbatim only for traceability.

## Hardware Topology

| Node | Role | Address | Hardware |
|------|------|---------|----------|
| GO2 | Robot | 192.168.123.161 | Unitree GO2 quadruped |
| Jetson | Companion | 192.168.123.18 | Orin NX, Cortex-A78AE 4/8 cores, 16GB RAM |
| PC | Dev/Observer | 192.168.123.10 | i7-7700 3.60GHz, 16GB RAM |

Network: wired Ethernet, all on 192.168.123.0/24.

## Key Measurements

### 1. HELIX Algorithm Performance: Jetson vs PC

All benchmarks run on identical Python scripts, same random seeds.

| Metric | PC (i7-7700) | Jetson (A78AE) | Ratio | Operational Need |
|--------|-------------|----------------|-------|-----------------|
| Anomaly throughput | 80,643 samp/s | 63,675 samp/s | 0.79x | ~100 samp/s |
| Log parser throughput | 248,282 msg/s | 156,231 msg/s | 0.63x | ~100 msg/s |
| Detection latency | 0.049 ms | 0.049 ms | 1.0x | <100 ms |
| Heartbeat miss latency | 200.7 ms | 200.7 ms | 1.0x | <2 s |

**Finding**: The Jetson achieves 63-79% of PC throughput. At HELIX's operational rate (~100 samples/sec), the Jetson exceeds requirements by >600x. Algorithmic overhead is negligible on the target hardware.

### 2. Cross-Device DDS Latency

Measured via 50 round-trip echo exchanges (PC publish → Jetson echo → PC receive).
**Source:** `T7 SSD: hardware_eval_20260403/results/cross_device_latency.txt` (no JSON artifact in `results/`).

| Metric | Value |
|--------|-------|
| RTT mean | 1.63 ms |
| One-way estimate | 0.81 ms |
| P95 RTT | 2.31 ms |
| Delivery | 50/50 (100%) |

**Finding**: Cross-device ROS 2 message transport adds <1 ms one-way latency. At HELIX's 10 Hz monitoring rate, this is 0.81% of the sensing period, negligible.

**Note:** This measurement is stored as a text log, not a structured JSON artifact. The numbers above are transcribed from that log. No independent replication artifact exists in `results/`.

### 3. Jetson Resource Headroom

Baseline measurement while GO2 stack (103 topics) is running, no HELIX.
**Source:** `T7 SSD: hardware_eval_20260403/results/jetson_resource_baseline.txt` (no JSON artifact in `results/`).

| Resource | Baseline (no HELIX) | HELIX measured (6-node canonical adapter path, Trial 7 (2026-04-17) 1-hr) |
|----------|-------|---------------|
| CPU idle | 82.4% | ~48% of one core (IMU included) / ~6% (IMU excluded) |
| RAM free | 13.0 GB / 15.7 GB | +282 MB plateau across 6 processes (plateau at t ~ 38 min) |
| Thermal | 43-48°C (throttle at 85°C) | +9°C (peak 52.9°C over 1 hr with cold-start) |
| Cores | 4 of 8 online | Needs 1 core |

**Finding**: The Jetson has substantial headroom. Prior to Trial 5 (2026-04-15) the HELIX resource cost was **projected** (<0.5% CPU, <50 MB RAM, +0.2°C) from PC measurements; those projections were `helix_core`-only numbers that omitted the adapter layer. The measured numbers above are for the full canonical adapter path (3 `helix_core` nodes + 3 `helix_adapter` nodes) against the live GO2 graph on the Jetson, Trial 7 (2026-04-17). Dominant cost is `helix_topic_rate_monitor` subscribed to `/utlidar/imu` at 250 Hz; excluding that topic via `helix_topic_rate_monitor.topics` drops adapter CPU by 88%.

### 4. GO2 Topic Landscape

103 ROS 2 topics discovered via DDS. Key active topics:

| Topic | Rate | Type | HELIX Relevance |
|-------|------|------|----------------|
| /utlidar/imu | 250 Hz | sensor_msgs/Imu | Potential anomaly metric |
| /utlidar/robot_odom | 150 Hz | nav_msgs/Odometry | Drift detection candidate |
| /utlidar/robot_pose | 18.7 Hz | geometry_msgs/PoseStamped | Position monitoring |
| /utlidar/cloud | 15.4 Hz | sensor_msgs/PointCloud2 | LiDAR health proxy |
| /gnss | 1 Hz | std_msgs/String | GPS fault detection |
| /multiplestate | 1 Hz | std_msgs/String | Config state monitoring |

**Finding**: Rich sensor data available at standard ROS 2 types. The GO2 publishes sufficient data for meaningful HELIX monitoring, but HELIX's current input interfaces (/helix/metrics, /helix/heartbeat) do not exist on the robot. Of the four HELIX inputs, only `/rosout` is reliably available natively; `/diagnostics` was seen once in Trial 1 (2026-04-03) from `twist_mux` (~2 Hz) but was confirmed absent across all 6 sport-API states tested in Trial 5 (2026-04-15) under `motion_switcher = normal`: see §9.

### 5. Perturbation Results

**Note:** No structured JSON artifact exists for these observations. The bag files `helix_rosout_perturbation` and `perturbation_test_publish` provide partial evidence for the injection test. The remaining claims are observational notes without machine-readable backing.

| Scenario | Executed? | Finding | Evidence |
|----------|-----------|---------|----------|
| External topic injection | Yes | Zero /rosout reaction from GO2, DDS isolation confirmed | Bag files in `T7 SSD: hardware_eval_20260403/bags/` |
| Topic rate baseline | Yes | Stable rates: IMU ±1%, odom ±1% across captures | `results/bag_rate_analysis_cross_3bags.json` |
| Node lifecycle observation | No | Nodes not discoverable from external machines |, |
| Network latency perturbation | No | Deferred, requires human operator present |, |

**Finding**: The GO2's topic rates are highly stable, making rate-based anomaly detection viable. Node-level monitoring requires a different approach (topic liveness, not node discovery).

### 6. Adapter-Based Anomaly Detection on Live GO2

A passive adapter bridged 5 GO2 topic rate streams and 2 JSON state streams into `/helix/metrics`. HELIX's anomaly detector ran for 60 seconds on the PC observing the live GO2 graph. The Trial 1 (2026-04-03) / Trial 2 (2026-04-06) runs used the predecessor monolithic script `passive_adapter.py`, archived at `hardware_eval_20260406/scripts/passive_adapter.py`. The canonical main-branch path is now the `helix_adapter` ROS 2 package (lifecycle nodes `helix_topic_rate_monitor`, `helix_json_state_parser`, `helix_pose_drift_monitor`), launched via `ros2 launch helix_bringup helix_adapter.launch.py`.

| Metric | Value | Source |
|--------|-------|--------|
| FaultEvents emitted | 4 | `results/helix_overhead_with_adapter.json` |
| Fault source | `/utlidar/cloud` rate fluctuation | ibid. |
| Peak Z-score | 5.52 | ibid., first emitted event |
| Consecutive violations per event | 3 | ibid., each event states "3 consecutive samples" |
| Adapter metrics published | rate_hz/utlidar_robot_pose, rate_hz/gnss, rate_hz/multiplestate, rate_hz/utlidar_imu, rate_hz/utlidar_cloud, gnss/satellite_total, gnss/hdop, go2_state/volume, go2_state/obstaclesAvoidSwitch, pose/displacement_rate_m_s |, |

**Finding**: HELIX flagged a rate fluctuation in the LiDAR point cloud topic when bridged through a passive adapter. Each of the 4 emitted FaultEvents was triggered after 3 consecutive Z-score violations (Z > 3.0). Whether this fluctuation represents a genuine sensor anomaly or normal DDS transport jitter is unknown, no ground-truth labeling exists.

### 7. /diagnostics Discovery (Trial 1 (2026-04-03): superseded by §9)

`/diagnostics` was observed once in Trial 1 (2026-04-03) being published by what appeared to be GO2's `twist_mux` node at ~2 Hz with velocity-topic masking status and timing. It was already absent in the April 2 capture before the first trial and absent again in Trial 2 (2026-04-06).

**Status:** Superseded by Trial 5 (2026-04-15, §9), which deliberately cycled the GO2 through 6 sport-API states under `motion_switcher = normal` and never observed a publisher on `/diagnostics`. The Trial 1 (2026-04-03) sighting is treated as **non-reproducible under default operating conditions**. Treat the GO2's native HELIX-input coverage as **1/4** (`/rosout` only) unless and until `/diagnostics` is reproduced.

## HELIX Attachability Assessment (Updated)

| HELIX Component | Current Input | GO2 Availability | Gap |
|----------------|---------------|------------------|-----|
| Heartbeat Monitor | /helix/heartbeat | Not available | Needs bridge nodes publishing heartbeats on behalf of GO2 nodes |
| Anomaly Detector (metrics) | /helix/metrics | BRIDGED via the `helix_adapter` package | Adapter publishes rate + JSON-derived + pose-drift metrics (Trial 1/2 used the now-archived `passive_adapter.py`) |
| Anomaly Detector (diagnostics) | /diagnostics | Not reliably available (Trial 5 (2026-04-15): 0 publishers across 6 sport-API modes; Trial 1 (2026-04-03) sighting unreproduced) | Treat as unavailable for HELIX attachability accounting |
| Log Parser | /rosout | AVAILABLE | Works, but low-rate when robot is idle |

### What Would Make HELIX Attachable Today

1. **Topic rate monitor**: subscribe to high-rate topics (IMU, odom, lidar) and compute rolling rate statistics. Deviation = fault signal.
2. **JSON state parser**: parse /multiplestate and /servicestate strings to extract structured state for anomaly detection.
3. **Pose drift monitor**: subscribe to /utlidar/robot_pose and compute rolling displacement statistics.
4. **Build unitree_go packages** on the PC/Jetson to unlock /lowstate (joint temperatures, motor currents) and /sportmodestate (gait mode, foot forces).

## Evidence Classification

### Observed on Hardware
- Hardware specs and thermal state of Jetson Orin NX
- GO2 topic landscape with 121-153 active topics (varies by trial and operating mode)
- DDS cross-device latency (PC ↔ Jetson): 0.81 ms one-way
- HELIX algorithmic performance on Jetson (benchmark suite): 64K samp/s
- Jetson resource baseline while GO2 stack runs: 82% idle, 13GB free
- Topic isolation under external injection
- Bag captures with real sensor data (34,547+ messages across multiple bags)
- **HELIX ROS 2 nodes running on PC observing live GO2 graph (60 seconds)**
- **Passive adapter bridging GO2 topics to /helix/metrics**
- **4 FaultEvents from LiDAR rate fluctuation (unconfirmed as fault)**
- **/diagnostics observed once in Trial 1 (2026-04-03) from twist_mux at ~2 Hz (unreproduced in Trials 2 and 5; treated as non-reliable)**
- **Measured HELIX overhead: 41.7 MB RSS, 22.3% CPU (PC, with adapter)**

### Inferred from Hardware
- ~~HELIX resource overhead on Jetson, projected from PC measurement × algorithmic scaling factor~~ → **MEASURED (Trials 5-7, see §3, §15, §17)**
- Long-term rate stability, projected from multiple 30-second captures with <1% CV
- Adapter viability for sustained monitoring, demonstrated for 60 seconds only

### Open validation items
- ~~HELIX running as persistent ROS 2 service on GO2/Jetson~~ → **VALIDATED (Trial 5 (2026-04-15): 30 min; Trial 7 (2026-04-17): 1 hr with RSS plateau at ~40 min)**
- HELIX detecting a confirmed fault from a real GO2 fault condition (ground-truth injection validated LOG_PATTERN in Trial 5 (2026-04-15); ANOMALY events captured in Trials 6 (2026-04-16) and 7 (2026-04-17) are natural statistical-noise crossings, not confirmed faults)
- Log parser with GO2-specific rules against real GO2 error logs
- ~~HELIX end-to-end latency on Jetson (helix_msgs not built on Jetson)~~ → **PARTIAL: Trial 5 (2026-04-15) measured ~1.8 s /rosout → /helix/faults on Jetson under injected ERROR log**
- Recovery or intervention actions
- ~~Long-duration stability (>5 minutes)~~ → **VALIDATED: 20 min under concurrent load (Trial 6 (2026-04-16)); 1 hr cold-start (Trial 7 (2026-04-17)). Multi-hour / days-scale still out of scope.**
- Performance under Jetson thermal throttling (Trial 7 (2026-04-17) peak 52.9°C, 32°C below the 85°C throttle, so not yet stressed)
- Multi-platform attachability comparison

## Bag Inventory

| Bag | Messages | Duration | Key Content |
|-----|----------|----------|-------------|
| helix_baseline_30s | 16,722 | 39.8s | IMU 250Hz, odom 150Hz, pose 19Hz |
| helix_topic_rates | 16,649 | 39.7s | Rate measurement duplicate |
| sensor_30s | 906 | 34.8s | Pose 19Hz + status topics |
| baseline_30s | 236 | 34.6s | GNSS, audiohub, multiplestate |
| helix_rosout_perturbation | 22 | 38.1s | External injection test |
| perturbation_test_publish | 12 | 12.5s | Novel topic publish test |

All bags verified readable with `ros2 bag info`. Sidecar metadata files included.

---

## Trial 5 update: 2026-04-15 (artifacts in `T7:LABWORK/HELIX/hardware_eval_20260415/`)

### 8. 30-minute persistent HELIX deployment on Jetson vs live GO2

All three lifecycle nodes ran on the Jetson Orin NX for 1780 s (target 1800 s)
against the live GO2 stack. Result: ALL `success_criteria` true
(`no_oom`, `no_thermal_throttle`, `lifecycle_active_throughout`).

| Metric | Heartbeat | Anomaly | Log Parser |
|--------|----------:|--------:|-----------:|
| RSS mean (MB) | 38.7 | 38.6 | 38.0 |
| RSS max (MB) | 41.3 | 41.0 | 39.3 |
| CPU mean (%) | 0.61 | 0.41 | 0.40 |
| `first_death_elapsed_s` | null | null | null |

Thermals: `cpu_max 54.97 °C, gpu_max 50.72 °C, soc_max 53.28 °C, tj_max 55.63 °C`,
no throttle observed across 1790 tegrastats samples.
Artifact: `results/jetson_persistent_30min_v3/jetson_persistent_30min.json`.

### 9. /diagnostics: re-verified absent under motion_switcher = normal

Cycled GO2 through 6 sport-API states under default motion_switcher mode.
Across all 6 captures (`baseline_idle`, `damp_on_standing`, `recovery_stand`,
`balance_stand_walk`, `obstacles_avoid_on`, `stand_down + damp`),
`ros2 topic info -v /diagnostics` returned **`Unknown topic`**, `Publisher count: 0`,
`ros2 topic hz` warned `does not appear to be published yet`. The
**Section-7 claim that twist_mux publishes /diagnostics is not reproduced**
under motion_switcher = normal. Modes `ai` and `advanced` were not tested
this trial (operator-safety rationale); the twist_mux hypothesis remains
unverified for those modes. Artifact: `results/diagnostics_mode_matrix.json`.

### 10. Ground-truth fault injection on Jetson with HELIX deployed

12-min HELIX run on Jetson with 4 injection scenarios:

| # | Injection | Faults emitted | Detection latency | Match? |
|---|-----------|---------------:|-------------------|:------:|
| 1 | `/rosout` ERROR matching `nav2_costmap_fail` regex | **1** | **~1.8 s** | YES |
| 2 | LiDAR cover ~41 s (physical) | 0 | n/a | NO (gap) |
| 3 | 10000-msg flood on `/test/spam` | 0 | n/a | NO false-positive |
| 4 | USB mic disconnect ~35 s (physical) | 0 | n/a | NO (gap) |
| 5 | `kill -9` of GO2 node | INFEASIBLE (no SSH to MCU, GO2 nodes invisible to `ros2 node list`) |, | n/a |

**Headline:** end-to-end log-pattern detection works on hardware with low
latency. The 3 zero-fault outcomes for physical / network injections concretely
demonstrate the attachability gap predicted by `GO2_ATTACHABILITY_UPDATE.md`:
without an adapter bridging LiDAR rate / USB events / unrelated topics into
HELIX's 4 subscriptions, those signals are invisible.
Artifact: `results/ground_truth_injection.json`.

### 11. Operator-safety incident (documented for reproducibility)

A `Damp` (sport_api 1001) command issued during Task-5 mode cycling was
sent while the GO2 was standing, the script had read `sportmodestate.mode = 0`
and incorrectly inferred "robot is laying". `body_height` was the correct
pose indicator (≈ 0.32 m standing vs ≈ 0.07 m down). The robot collapsed
under released torque; no damage; recovered with `RecoveryStand` (1006).
Lessons recorded in `notes/incident_damp_collapse.md`.

### Updated "Observed on Hardware" additions (Trial 5 (2026-04-15))

- HELIX 3-node lifecycle deployment on Jetson, 30 min, 0 deaths, success_criteria true
- Log-pattern fault end-to-end via `/rosout` → log_parser → `/helix/faults` (latency ~1.8 s)
- `/diagnostics` confirmed UNPUBLISHED across 6 sport-API states under motion_switcher=normal
- Hardware-grounded confirmation of LiDAR/USB attachability gap (3 physical injections, 0 detections)

---

## Trial 6 update: 2026-04-16 (Phase 2; artifacts in `hardware_eval_20260416/jetson_live_copy_phase2/`)

### 12. Packaged `helix_adapter` live on GO2, all three fault paths end-to-end

First hardware run of the main-branch `helix_adapter` ROS 2 package (replacing the archived monolithic `passive_adapter.py`). All 6 lifecycle nodes (3 `helix_core` + 3 `helix_adapter`) came up via `ros2 launch helix_bringup helix_sensing.launch.py` and `helix_adapter.launch.py`, auto-configured and auto-activated.

**Dual positive control (CRASH + ANOMALY, PC-side publishers):**
- CRASH path: published `std_msgs/String("pc_test_node")` on `/helix/heartbeat` 15x at 10 Hz, then stopped. Detector emitted a single CRASH FaultEvent at 1.60 s (matches `check_interval_sec=0.5 x miss_threshold=3 = 1.5 s`); `_crashed_nodes` dedup correctly suppressed repeat emissions.
- ANOMALY path: published Float64MultiArray on `/helix/metrics` with 65 baseline samples at 10.0 +/- 0.1 followed by 5x spikes at 50.0. Detector emitted 3 ANOMALY FaultEvents (zscore 5.38 / 4.36 / 3.74 as the rolling window absorbed the outliers).

**Live GO2 anomaly detection:** during a 20-min stability run (1201 s, 120 samples) with concurrent load from two other projects on the same Jetson, the adapter plus anomaly_detector emitted **60 real ANOMALY FaultEvents** across 6 distinct metric labels:

| Metric (node_name field) | Faults | Comment |
|---|---:|---|
| `rate_hz/utlidar_robot_pose` | 18 | natural jitter on ~19 Hz topic |
| `rate_hz/utlidar_imu` | 15 | 250 Hz topic |
| `rate_hz/multiplestate` | 12 | 1 Hz topic, high relative jitter |
| `pose/displacement_rate_m_s` | 9 | real transient motion (robot was handled) |
| `rate_hz/utlidar_robot_odom` | 3 | ~150 Hz |
| `go2_state/obstaclesAvoidSwitch` | 3 | config-state transition |

The 9 pose-drift spikes (current 0.13-0.33 m/s vs window mean ~0.003 m/s) correspond to genuine robot motion events detected from live telemetry: the adapter's pose-drift subsystem is correctly picking up transients against a stationary window. The `obstaclesAvoidSwitch` fault reflects a real config-state toggle during the run.

### 13. 20-min stability under concurrent load

Trial 4 (2026-04-14) crashed at 866 s under the same concurrent load. Trial 6 (2026-04-16) ran through the same concurrency pattern and passed cleanly: all 6 nodes `active [3]` for every one of the 120 samples, 0 transitions, 0 deaths.

| Metric | First sample | Last sample | Peak |
|---|---|---|---|
| Total RSS (6 nodes) | 250.1 MB | 263.5 MB | 263.5 MB |
| Total CPU (sum) | n/a | n/a | 56.7% |
| Jetson load1 | 8.53 | 4.40 | 12.71 |
| Thermal max | 57.5°C | 56.9°C | 58.2°C |

**The +13 MB over 20 min (+0.7 MB/min) was left open at Phase 2**, either a leak or warm-up, and was resolved by Trial 7 (2026-04-17) (§15) as pre-plateau warm-up.

### 14. `sim_mode:=true` remap verified

Relaunched `helix_adapter.launch.py sim_mode:=true`. `ros2 topic info` confirms `helix_topic_rate_monitor` subscribes `/utlidar/cloud_throttled` instead of `/utlidar/cloud`; metric labels emit `rate_hz/utlidar_cloud_throttled` (other 13 labels unchanged).

### Updated "Observed on Hardware" additions (Trial 6 (2026-04-16))

- Packaged `helix_adapter` lifecycle stack end-to-end on Jetson vs live GO2
- All three fault types (CRASH, ANOMALY, LOG_PATTERN) validated end-to-end on hardware
- 60 real ANOMALY FaultEvents from live GO2 topic rates and pose-drift
- 20-min stability under concurrent load, past Trial 4's 866 s failure point
- `sim_mode:=true` topic remap verified

---

## Trial 7 update: 2026-04-17 (Phase 3; artifacts in `hardware_eval_20260416/jetson_live_copy_phase3/`)

### 15. 1-hour stability: RSS plateau, not leak

60-min run (3603 s, 360 psutil samples at 10 s) with all 6 lifecycle nodes `active [3]` from cold-boot Jetson. `alive_count == 6` across every sample.

**Total RSS grew 257.16 MB to 281.77 MB and plateaued**. Growth rate decelerated 7x between halves (0.717 MB/min for minutes 0-30, 0.103 MB/min for 30-60), and the total RSS was already flat at 281.77 MB from sample 226 (t ~ 38 min) through sample 359 (t ~ 60 min).

Per-node RSS and CPU over the hour. This table is the Python baseline the C++ port is scored against in `docs/cpp_parity_summary.md`:

| Node | RSS t=0 (MB) | RSS t=60 min (MB) | Delta (MB) | CPU mean (%) | CPU peak (%) |
|---|---:|---:|---:|---:|---:|
| `helix_pose_drift_monitor` | 51.08 | 56.15 | +5.07 | 2.32 | 2.90 |
| `helix_anomaly_detector` | 37.52 | 42.51 | +4.99 | 2.21 | 4.00 |
| `helix_heartbeat_monitor` | 35.44 | 40.05 | +4.61 | 0.53 | 0.70 |
| `helix_json_state_parser` | 37.45 | 41.93 | +4.48 | 0.96 | 2.00 |
| `helix_log_parser` | 37.38 | 40.36 | +2.98 | 0.32 | 2.00 |
| `helix_topic_rate_monitor` | 58.29 | 60.77 | +2.48 | 41.27 | 45.70 |

These deltas refute the Phase 2 hypothesis that the trend was a `topic_rate_monitor` callback leak: `topic_rate_monitor` had the *smallest* RSS growth (+2.48 MB) despite burning ~40x more CPU than any other node. Growth was spread evenly across all 6 processes (+2.5 to 5.1 MB each), consistent with ordinary Python heap warm-up.

**Faults during the run (idle GO2, no injections):** 151 ANOMALY events across 7 labels, dominated by low-rate topics (`/multiplestate` 49, `/gnss` 48, `/utlidar/robot_pose` 19). All are natural statistical-noise crossings on Z >= 3 against tight rolling-window baselines on 1-Hz topics; no real faults were induced. No CRASH events (nothing was publishing `/helix/heartbeat`), no LOG_PATTERN events (no log rules fired).

### 16. Trial 1 (2026-04-03) benchmark reproduction: +/-2% across the board

Pure-Python benchmarks re-run on the Jetson immediately after stack teardown:

| Benchmark | 2026-04-06 | 2026-04-17 | Delta |
|---|---:|---:|---|
| Anomaly detection throughput | 63,433 samp/s | 62,225 samp/s | -1.9% |
| Anomaly detection latency (mean) | 0.0492 ms | 0.0488 ms | -0.8% |
| Anomaly detection latency (p95) | 0.0504 ms | 0.0506 ms | +0.4% |
| Heartbeat miss latency (mean) | 200.5 ms | 200.3 ms | -0.1% |
| Heartbeat miss latency (p95) | 200.9 ms | 200.3 ms | -0.3% |
| Log-parser throughput | 154,798 msg/s | 154,915 msg/s | +0.08% |
| Log-parser accuracy (22 cases) | 22/22 | 22/22 | identical |

**All within +/-2%** 11 days after Trial 1 (2026-04-03).

### 17. IMU-excluded overhead: adapter CPU is one-topic-list-edit tunable

Relaunched with `/helix_topic_rate_monitor/topics` set to the 5-topic list (drop `/utlidar/imu`) before `configure`. 60 s psutil sampler post-activate:

| Node | CPU (%) with IMU (Phase 3 1-hr) | CPU (%) no-IMU | Delta |
|---|---:|---:|---:|
| `helix_topic_rate_monitor` | 41.27 | 2.58 | -94% |
| `helix_pose_drift_monitor` | 2.32 | 0.35 | -85% |
| `helix_anomaly_detector` | 2.21 | 1.80 | -19% |
| `helix_json_state_parser` | 0.96 | 0.73 | -24% |
| `helix_heartbeat_monitor` | 0.53 | 0.30 | -43% |
| `helix_log_parser` | 0.32 | 0.10 | -69% |
| **Sum** | **47.61** | **5.86** | **-88%** |

The 250 Hz `/utlidar/imu` rate-monitor callback alone accounts for ~94% of `topic_rate_monitor`'s CPU and ~88% of the whole 6-node adapter stack. **For deployments where `/utlidar/imu` rate monitoring is not required, drop it from `helix_topic_rate_monitor.topics`: adapter CPU drops from ~48% of one Jetson core to under 6%, with no effect on the fault-detection paths for the other 5 topics.**

### Updated "Observed on Hardware" additions (Trial 7 (2026-04-17))

- 1-hour RSS plateau at 282 MB, no leak, which refutes the Phase 2 attribution
- Per-node Python RSS and CPU baseline for all 6 lifecycle nodes (§15), the reference the C++ port is scored against
- Trial 1 (2026-04-03) benchmark numbers reproduce within +/-2% across 11 days
- Adapter CPU is configurable from 48% down to 6% via a single `topics` edit
- Thermal stable across 1 hr cold-start (peak 52.9°C, 32°C below throttle)
