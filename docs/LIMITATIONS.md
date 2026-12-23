# Limitations

Known limitations of the HELIX prototype in its current state.

## Synthetic Benchmark Limits

The standalone benchmarks test pure-Python ports of the detection logic against synthetic Gaussian data with known injected anomalies. Real sensor data differs from this test regime in several ways: noise characteristics are non-Gaussian and sensor-specific; distributions may be multi-modal or non-stationary; failures can be correlated across multiple channels simultaneously; and transient environmental effects (vibration, thermal drift, communication dropouts) produce patterns not represented in the synthetic data. The reported detection latency (~0.065 ms), throughput (~46K samples/sec), and perfect TPR/FPR should be understood as measurements of algorithmic correctness on well-behaved inputs, not as predictions of operational performance.

## Bounded Hardware Validation

HELIX has been executed on real hardware in eight bounded on-robot trials (2026-04-03 to 2026-04-23). Highlights:

- **Trial 1 (2026-04-03)** ran the three `helix_core` lifecycle nodes on a PC observing the live Unitree GO2 graph for 60 s, with a passive adapter bridging GO2 topics into `/helix/metrics`. Four FaultEvents were emitted from a `/utlidar/cloud` rate fluctuation; the fluctuation was not ground-truth labeled.
- **Trial 2 (2026-04-06)** reproduced Trial 1 after a 3-day gap (CV < 0.001 across the gap) and emitted 2 new FaultEvents from a `/utlidar/robot_pose` rate anomaly.
- **Trial 5 (2026-04-15)** ran the three `helix_core` lifecycle nodes natively on the Jetson Orin NX against the live GO2 stack for 1780 s with no out-of-memory, no thermal throttle, and no lifecycle deaths. In a separate 12-minute run in the same trial, a controlled `/rosout` log-pattern injection produced an end-to-end FaultEvent in ~1.8 s.
- **Trial 7 (2026-04-17)** 1-hour Jetson stability run, RSS plateau confirmed; baseline used for the Trial 8 (2026-04-23) C++ comparison.
- **Trial 8 (2026-04-23)** ran the full SENSE → DIAGNOSE → RECOVER stack on Jetson against the live GO2: 30 ANOMALY faults, 14 recovery hints (9× R1 STOP_AND_HOLD on utlidar metrics, 5× R2 RESUME), 14 audited actions (7 ACCEPTED, 7 SUPPRESSED_COOLDOWN), 3064 zero-twist `/helix/cmd_vel` messages during STOP states. The R1 schema fix the demo depends on landed on `main` in `82f7a15`, merged from `fix/r1-anomaly-schema-mismatch`. Same trial: 30-min C++ anomaly-detector parity vs the Python Trial 7 (2026-04-17) plateau: RSS 42.51 MB to 19.81 MB (−53.4%), CPU 2.21% to 0.80% (−63.8%); RSS missed the 30% design-doc target at 46.6%, CPU passed 12× (see `docs/cpp_parity_summary.md`).

Outside this evidence: continuous deployment, ground-truth-labeled fault detection, multi-day stability, and operation under environmental disturbance. Three controlled physical injections in Trial 5 (2026-04-15) (LiDAR cover, USB mic disconnect, `/test/spam` flood) produced 0 FaultEvents, those signals are invisible without an adapter explicitly bridging them. A Trial 8 (2026-04-23) UDP-block injection produced 0 ANOMALYs *during* the drop for a different mechanism (NaN handling, see *Detection Logic Limitations* below). See `docs/GO2_HARDWARE_EVIDENCE.md` and `hardware_eval_20260423/results/closed_loop_demo.md` for full evidence and bag inventory. Raw bags live under `hardware_eval_*/` on the T7 evidence drive; the main branch ships the algorithm, the tests, and the documented launch paths, not the bag artifacts.

## No Passive or Non-Intrusive Integration

The `helix_core` sensing nodes are not passive observers. The HeartbeatMonitor requires monitored nodes to explicitly publish heartbeat messages on a designated topic. HELIX's own lifecycle nodes now emit that heartbeat while active, so the stack can detect the death of one of its own tiers; until this was added no process published on `/helix/heartbeat` at all outside the demo fault injector, which left the monitor's registry permanently empty and made CRASH detection untestable against a real launch. GO2 nodes still do not emit heartbeats and remain outside its reach. The AnomalyDetector requires metric values to be forwarded onto `/helix/metrics`. The `helix_adapter` package narrows but does not eliminate this gap: it bridges a fixed, configured set of GO2 topics (rate, JSON state, pose drift) into `/helix/metrics` so the AnomalyDetector can run against a robot that does not natively publish HELIX-shaped inputs. There is still no automatic node discovery and no introspection of arbitrary topics, adapter coverage is exactly what the YAML configures and nothing more. Trial 5's three physical injections (LiDAR cover, USB mic disconnect, unrelated topic flood) produced 0 FaultEvents for this reason.

## Physical Recovery Actuation Scope

As of Trial 8 (2026-04-23), `helix_diagnosis` produces `RecoveryHint` messages and `helix_recovery` consumes them, applies the allowlist (`{STOP_AND_HOLD, RESUME, LOG_ONLY}`) and cooldown, and publishes audit events plus `/helix/cmd_vel`. The closed loop is observable end-to-end in the bag artifacts.

Scope of the Trial 8 result: the Trial 8 (2026-04-23) GO2 graph had 0 downstream subscribers on `/helix/cmd_vel`, so STOP_AND_HOLD published zero-twist into a void and did not physically command the robot. The current source includes a `twist_mux` fallback, a canonical closed-loop launch path, and an offline bag validator that requires both muxed zero commands and odometry-confirmed stopping. Those paths have unit-level validation only. A new physical run must still prove the installed graph, the command handoff, and the robot's response before HELIX can be described as a physical safety intervention.

## Nothing Stops the Robot if RECOVER Dies

If RECOVER is killed or freezes during a stop, `twist_mux` passes nav's commands
on again after 0.5 s. The heartbeat monitor reports the crash, but no component
acts on it. HELIX also has no control over what the robot's driver does when
`/cmd_vel` goes silent. See [STOP_CHAIN.md](STOP_CHAIN.md).

## False Stop at Startup

HELIX can raise a STOP for a healthy source 2 to 4 s after it starts. Until a source
is connected, the rate monitor calls it stale, and the detectors count those
readings. The first real rates are then compared with a baseline of only two or
three values, which completes the anomaly. DIAGNOSE releases the hold after 3 s
without a fault.

This is the safe direction, but it is false. Starts with a STOP, on one busy CPU
([`results/startup_false_stop.json`](../results/startup_false_stop.json)):

| | FastDDS | CycloneDDS |
|---|---|---|
| Source started just before the rate monitor | 8 of 44 | 0 of 12 |
| Source started 1.7 s after it | 14 of 28 | 0 of 4 |

Start the sources before HELIX to make it less likely.

## Frozen Processes

HELIX's nodes are careful after a freeze ([ARCHITECTURE.md](../ARCHITECTURE.md)),
but gaps remain:

- A frozen RECOVER sends no zeros, so nav drives until it runs again.
- **Messages sent to a frozen node can be lost.** In a test, a STOP sent 8.5 s into
  a 9 s freeze under CycloneDDS never arrived, and the robot was not held. DIAGNOSE
  repeats the STOP while a fault goes on, but a single one, from a critical log
  line, is not repeated.
- **A lost RESUME holds the robot.** DIAGNOSE sends it once. If RECOVER is frozen for
  long enough to lose it, the robot is held until the next STOP and RESUME.
- **Freezing only the rate monitor can release a stop.** In a test, it was frozen for
  4 s while a sensor was dead. DIAGNOSE then saw no fault for 3 s and took that for
  the all-clear. It does not ask whether the monitors are running.
- A detector delays a fault after a stall if samples come only once a second, as
  `/diagnostics` does: to 5 to 7 s instead of 2.
- After about 10 s, the DDS lease, other processes drop the frozen one. Its first
  messages after the resume, including `not_running`, can be lost.
- While pauses keep coming, no rate is known, so a source that slows down goes
  unnoticed. One that dies is still noticed, but later: after 8 s under CycloneDDS
  and 16 s under FastDDS, with a 0.3 s stall every 3 s. `test_two_clocks.py` allows
  12 s and 25 s, so it would not notice FastDDS getting slower within that.
- `json_state_parser` and the context buffer report that they were frozen, but
  repeat their last values without marking them old. `twist_mux` and the explainer
  do not notice a freeze.

Tested in software with SIGSTOP and emulated clock steps. Nothing was frozen on
the robot.

## Wall-Clock Steps in twist_mux

`twist_mux` (tested: 4.3.0, Humble) times out its inputs on the node clock,
which is the wall clock on a robot. After a step back, an input that had
already timed out counts as live again. In software tests with emulated clock
steps (not repeated with real ones), an idle
`/teleop/cmd_vel` (priority 200) then masked both HELIX's stop and nav, and
`/cmd_vel` was completely silent. This lasts for the size of the step minus the
time the joystick had been idle, plus the 0.5 s timeout.

HELIX cannot prevent this. RECOVER detects it and raises an error-level fault
(`mux_output_topic`, see [ARCHITECTURE.md](../ARCHITECTURE.md)), but whether
the robot stops then depends on the command timeout of its driver, which has
not been verified. Set the clock before starting the stack and do not step it
while running (for example, let chrony slew), or restart `twist_mux` afterwards.

## Wall-Clock Steps and CycloneDDS

CycloneDDS, the robot's RMW, waits on the wall clock in two places.

- **A node that is waiting** sleeps through a step back until its next message.
  HELIX's Python nodes wake themselves. The C++ anomaly detector does not: it
  wakes on every metric, but its heartbeat can pause if no metrics arrive.
- **CycloneDDS's own threads** stop for about the size of the step. Processes can
  then lose each other for about 6 s. That starts about 1 to 7 s plus the size of the
  step after it, depending on when the processes were started.

The second was measured with real clock steps in a virtual machine, with plain ROS 2
publishers and subscribers and no HELIX code
([`results/cyclonedds_step_repro_vm.json`](../results/cyclonedds_step_repro_vm.json)):

| Step back | Pairs that lost each other |
|---|---|
| none, 1 s, 2 s | 0 of 24 |
| 3 s | 1 of 8 |
| 5, 12, 30, 60 s | 32 of 32 |
| 30, 55 s, with a 60 s lease | 0 of 16 |

These pairs were all started together. With staggered starts, a review of this work saw
3 of 4 pairs lose each other at 3 s, and one pair survive a step of 5 s. So a loss is
possible from 3 s on, likely from 5 s, and not certain.

**HELIX does not prevent this.** Stop commands can be lost in that time, although
RECOVER keeps publishing, and a healthy sensor can look dead. Do not step the clock
back while the stack runs; restart every ROS 2 process if it happened.

CycloneDDS's setting `Discovery/LeaseDuration` (10 s by default) is an option: 60 s
avoided the loss above. The price is that a process that dies is noticed later by its
peers. It was tried only in the virtual machine, not with HELIX or on the robot, and
HELIX does not set it.

## No End-to-End Field Deployment

The system has not been tested under real operational conditions. There is no evidence of sustained operation, no measurement of false alarm rates over extended periods, and no evaluation under the environmental disturbances (terrain variation, payload changes, weather, network instability) that characterize field robotics.

## No Multi-Robot or Distributed Testing

All testing assumes a single robot with co-located nodes. The architecture has not been evaluated in multi-robot scenarios, across network boundaries, or with the DDS discovery and QoS configurations required for distributed ROS 2 deployments.

## Detection Logic Limitations

- **AnomalyDetector**: The Z-score method assumes the baseline data is roughly Gaussian. For sensor channels with skewed, heavy-tailed, or multi-modal distributions, the Z-score threshold will produce systematically biased detection rates. No adaptive windowing, no distribution fitting, and no learning-based detection is implemented.
- **Stale-topic physical validation gap (AnomalyDetector to topic_rate_monitor)**: Trial 8 (2026-04-23) confirmed that the then-current path rejected the NaN emitted for a silent topic, producing zero ANOMALY events during a 44 s UDP block. The current Python and C++ detectors include a dedicated stale-NaN path and unit tests that require a `violation_type=stale` fault. This repair is validated in unit tests; its timing and false-alarm behavior against a physical GO2 sensor dropout are outside the current evidence.
- **LogParser**: Detection depends entirely on pre-defined regex rules. Log messages that do not match any rule are silently ignored. There is no anomaly detection on log content, no frequency-based alerting, and no mechanism to learn new fault patterns from log data.
- **HeartbeatMonitor**: Uses a fixed timeout with a consecutive-miss threshold. There is no adaptive timeout based on observed communication latency, and no distinction between a node that has crashed and a node that is alive but slow.
- **Context tier had never actually run**: `context_buffer` raised `ValueError` inside its `/helix/node_health` callback on the first message after activation (rclpy delivers `DiagnosticStatus.level` as a one-byte `bytes`, and `int(b'\x00')` raises), so the node died roughly a second into every trial, including Trial 8 (2026-04-23). Nothing consumed its `GetContext` service, so the loss was silent and no result depending on the diagnosis tier's context snapshot should be assumed to have had one. Fixed with a regression test; the repaired node has run only in simulation so far.

## Threats to Validity

### Construct Validity

The benchmarks measure detection performance on synthetic Gaussian data with cleanly injected anomalies (values beyond a known threshold). This operationalization of "fault detection" does not capture the full complexity of real faults, which may manifest as subtle distributional shifts, correlated multi-channel deviations, or intermittent transient events. The construct measured (detection of point anomalies in Gaussian data) is a necessary but not sufficient proxy for the construct of interest (detection of real robot faults).

### Internal Validity

The standalone benchmarks isolate the detection logic from ROS 2 runtime effects (scheduling jitter, callback queuing, DDS serialization overhead, timer drift). Performance within a running ROS 2 graph may differ due to these factors. Additionally, the unit tests exercise individual nodes but do not test the full pipeline under sustained load or with realistic message rates.

### External Validity

The detection nodes have been tested against a narrow set of fault types: heartbeat timeout, Z-score threshold exceedance, and regex-matched log patterns. Generalization to fault types not represented in this set (hardware degradation, firmware errors, environmental interference, multi-node cascading failures) is not established. Similarly, the architecture has been developed and tested only within standard ROS 2 desktop environments; behavior on resource-constrained embedded platforms (Jetson Orin) and with non-standard DDS configurations is unknown.

## What is open, summary

- **Nothing outside the recovery node enforces a stop.** The heartbeat monitor reports its death, but no component acts on it. Independent stop enforcement is being built for version 3 and is not verified.
- **The last links are untested:** the GO2's driver and motion controller have never received a stop from this code in a recorded run on `main`. [Every link, with its status](STOP_CHAIN.md). At least one public driver would drop it: [`go2_ros2_sdk`](https://github.com/abizovnuralem/go2_ros2_sdk/blob/b440609591a249e7bdd4bbc88e056a3660575447/go2_robot_sdk/go2_robot_sdk/application/services/robot_control_service.py#L22-L32) sends a move command only if a velocity is not zero, so HELIX's zero velocity would never reach the robot through it. This is from reading its source, not from a test.
- **False stops at startup.** HELIX can ask for a stop 2 to 4 s after it starts although the sensor is healthy, because it compares the first readings with a baseline of two or three values. In software on a busy CPU, with the sensor started first, this happened in 8 of 44 starts with FastDDS and in none of 12 with CycloneDDS ([data](../results/startup_false_stop.json)). Proposed, not built: no verdict before a minimum number of real readings, while a sensor that never connects is still reported.
- **Late faults on slow topics.** With one sample per second, as on `/diagnostics`, a stall of the detector delays a fault to 5 to 7 s instead of 2 s. Proposed, not tested: raise the detector's restart limit from 1.0 to 1.5 s.
- **The all-clear is not checked.** After 3 s without a fault report, the hold ends. HELIX does not ask whether the monitors were running in that time ([limitations](LIMITATIONS.md)).
- **`twist_mux` uses the wall clock.** After a step back, an idle joystick can block both the stop and navigation.
- **Few hardware runs.** One robot, runs of up to an hour, one successful injected detection.
