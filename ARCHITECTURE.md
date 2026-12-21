# HELIX Architecture

HELIX is a fault-supervision layer for ROS 2 robots. It monitors the live
graph, decides whether a fault is stop-worthy, holds the robot through a
single motion arbiter, and produces operator-readable explanations. Its only
recovery actions are hold and release: it does not restart, reconfigure or
repair anything.

There are two runtime profiles. The Python profile (below) is the reference.
The native profile (`helix_native.launch.py`) runs the same path as C++
processes and folds Diagnose and Recover into one supervisor; see
[Native profile](#native-profile) and [`docs/NATIVE_RUNTIME.md`](docs/NATIVE_RUNTIME.md).

In the Python profile the tiers run as independent ROS 2 lifecycle nodes:

| Tier | Package | Subscribes | Publishes |
|---|---|---|---|
| Sense | `helix_core`, `helix_sensing_cpp`, `helix_adapter` | live ROS 2 graph, `/helix/metrics` | `/helix/faults` (FaultEvent) |
| Diagnose | `helix_diagnosis` | `/helix/faults` | `/helix/recovery_hints` (RecoveryHint) |
| Recover | `helix_recovery` | `/helix/recovery_hints` | `/helix/hold` (HelixHold state), `/helix/recovery_actions` (audit) |
| Arbitrate | `helix_arbiter` | `/helix/hold`, `/teleop/cmd_vel`, `/nav/cmd_vel` | `/cmd_vel` (Twist, sole publisher), `/helix/arbiter/status` |
| Explain | `helix_explanation` | `/helix/faults` | operator-facing summaries (advisory, off the safety path) |

The overview diagram lives in the project README (`## Architecture`); this
document is the prose detail.

## Sense

Three lifecycle nodes publish structured `FaultEvent` messages to
`/helix/faults`:

- **`anomaly_detector`** (`helix_core`, with a C++ port in
  `helix_sensing_cpp`). Subscribes to `/helix/metrics`, keeps a rolling
  per-metric window, and evaluates each new sample's z-score against the
  window *before* appending it, so the new sample cannot contaminate the
  baseline it is judged against. A fault fires only when the z-score crosses
  the configured threshold on `consecutive_trigger` samples in a row. NaN
  samples (from stale upstream topics) are counted as violations.
- **`heartbeat_monitor`** (`helix_core`). Subscribes to expected heartbeat
  topics. A fault fires when a monitored topic misses `miss_threshold`
  consecutive heartbeats within the configured timeout.
- **`log_parser`** (`helix_core`). Matches `/rosout` (or any configured log
  topic) against a regex rule set, emitting a fault on each match.

`helix_adapter` bridges robot-specific telemetry into the HELIX shape so the
sensing nodes can run against robots that do not natively publish
`/helix/metrics`. Three lifecycle nodes ship today: `topic_rate_monitor`
(per-topic message rate as `rate_hz/<topic>`; NaN when stale),
`json_state_parser` (extracts numeric and boolean fields from JSON payloads),
and `pose_drift_monitor` (rolling displacement rate).

## Diagnose

`helix_diagnosis` is a lifecycle node with a small state machine
(`IDLE` / `STOP_AND_HOLD`) and a first-match-wins rule table:

- **R1.** A `rate_hz/utlidar*` ANOMALY at ERROR severity emits a
  STOP_AND_HOLD hint with confidence 0.9.
- **R2.** A RESUME hint fires from a timer once the anomaly stream has been
  quiet for `anomaly_clear_seconds`.
- **R3.** A LOG_PATTERN fault emits a STOP_AND_HOLD hint.
- **R4.** A heartbeat-loss CRASH fault emits a `LOG_ONLY` hint, so in the
  Python profile a dead sensing node never stops anything. The native
  supervisor makes a CRASH of a critical node stop-worthy.

The rules live in `helix_diagnosis.rules` as pure functions and are
unit-testable without ROS 2. `RecoveryHint` messages are published to
`/helix/recovery_hints`.

A `/helix/get_context` client is created at configure time for future
context-aware rules; the rules in this release match on `FaultEvent` fields alone.

## Recover

`helix_recovery` is the only node in HELIX that publishes actuation
commands. It consumes `RecoveryHint` messages, applies the `SafetyEnvelope`
(enable flag, per-fault-type cooldown, action allowlist
`{STOP_AND_HOLD, RESUME, LOG_ONLY}`), and emits an audit `RecoveryAction`
on every decision (`ACCEPTED`, `SUPPRESSED_DISABLED`,
`SUPPRESSED_ALLOWLIST`, `SUPPRESSED_COOLDOWN`).

The node publishes its hold state on `/helix/hold` at 20 Hz for as long as it
is active, holding or not. `helix_arbiter`, the single publisher of
`/cmd_vel`, forces its output to zero while that state is asserted, stale, or
missing. RESUME clears the hold and never produces velocity. RESUME is exempt
from cooldown, and a STOP that arrives while not holding is never cooled down.
The old zero-twist on `/helix/cmd_vel` for `twist_mux` is opt-in legacy
(`enable_twist_mux:=true`); see [`docs/MOTION_ARBITRATION.md`](docs/MOTION_ARBITRATION.md)
for why `twist_mux` cannot stop the robot.

`auto_activate_recovery` is `false` by default in the bringup; recovery is
intentionally opt-in.

## Native profile

`helix_native.launch.py` runs six C++ processes: rate monitor, anomaly
detector, log parser, `helix_supervisor`, `helix_arbiter` and the GO2 sport
sink. `helix_supervisor` (`helix_supervisor_cpp`) replaces
`heartbeat_monitor`, `diagnosis_node`, `context_buffer` and `recovery_node`
with one ROS-free, deterministic state machine:

```
STARTING -> NOMINAL -> HOLD_REQUESTED -> HOLD_APPLIED -> STOP_ACKED -> STOP_CONFIRMED
                          (arbiter ack)   (StopMove code 0)  (measured still)
            any ack or measured stop late -> STOP_UNCONFIRMED (hold stays)
all stop-worthy faults cleared -> CLEARING (clear_hold_s) -> release | AWAIT_RELEASE
```

- A fault stays active until evidence clears it: a detector clear record
  (ANOMALY), continuous heartbeats (CRASH), or an operator release (latched
  critical LOG_PATTERN). Silence never clears a fault.
- Stop-worthy: R1 (`rate_hz/utlidar*` ANOMALY, severity >= 2), R3 (critical
  log pattern), R4 (CRASH of a critical node, including one that never
  started).
- `hold = would_hold && actuation_enabled`. Turning actuation off never
  hides what the machine would do.
- `SupervisorStatus` publishes every stage timestamp on the host steady
  clock. `SinkStatus` carries the StopMove ack and the measured-stop flag
  from `/api/sport/response` and `/lf/sportmodestate`.

## Explain

`helix_explanation` is an advisory tier. It wraps a `llama-server` sidecar
(Qwen2.5-1.5B-Instruct Q4_K_M on the Jetson) and generates a plain-language
summary for each `FaultEvent`. The LLM call runs inside a
`ThreadPoolExecutor` so it cannot back-pressure the ROS executor;
schema-constrained JSON decoding (`response_format: json_schema`) keeps the
output parseable; a deterministic template is always published *first* and
the LLM annotation arrives later, if at all. The Recover allowlist is the
hard safety gate; the Explain tier never publishes actuation.

`llm_enabled` ships `false` by default, and the tier is covered by unit tests. The Jetson llama-server deployment
runbook is in [`docs/LLAMA_SERVER_JETSON_SETUP.md`](docs/LLAMA_SERVER_JETSON_SETUP.md).

## Lifecycle and Bringup

All HELIX nodes are ROS 2 managed (lifecycle) nodes. `helix_bringup`
provides:

- `helix_sensing.launch.py` auto-transitions the three `helix_core` nodes
  through `configure -> active`.
- `helix_adapter.launch.py` does the same for the three `helix_adapter`
  nodes.
- `helix_closedloop.launch.py` brings up the full Sense + Adapter +
  Diagnose + Recover stack plus `helix_arbiter` (auto-activated; it holds
  zero until recovery is live). `enable_twist_mux:=true` swaps in the legacy
  `twist_mux` path instead.
- `fault_injector` publishes synthetic anomalies for local testing.

## Design Choices

### Evaluate-before-append on the Z-score window

The anomaly detector evaluates `(sample - window_mean) / window_std`
against the *existing* history before appending the new sample. A spike
cannot inflate the baseline it is being compared against.

### Pure-function rule and envelope cores

`helix_diagnosis.rules` and `helix_recovery.SafetyEnvelope` are deliberately
ROS-free and pure-function. Every safety-relevant branch is exercised by
unit tests without an `rclpy` spin (allowlist, cooldown, RESUME exemption,
disabled rejection). This is what makes the recovery tier auditable from
the test suite alone.

### HELIX holds; it never commands velocity

`helix_arbiter` is the only `/cmd_vel` publisher, and HELIX enters it as a
hold state, not as a competing velocity source. An earlier version of this
section claimed that a recovery crash would make `twist_mux` time out and
emit zero. That is false: measured against the real twist_mux 4.3.0, it
publishes nothing when every input is stale, so the consumer keeps its last
command. The arbiter instead publishes on a timer and treats a missing or
stale HELIX state as a hold (recovery SIGKILL to zero output: 475 ms median,
off-robot).

### RESUME is exempt from cooldown

`SafetyEnvelope.evaluate` skips the cooldown check when the action is
`RESUME`, and a RESUME never writes a cooldown bucket. The cooldown exists
only to damp STOP_AND_HOLD flapping; a state-clearing release must not be
suppressible by the stop it is clearing. Regression tests cover this.

## Hardware Validation Boundary

Eight on-robot trials on a Unitree GO2 with a Jetson Orin NX (2026-04-03 to
2026-04-23) cover persistent Jetson deployment, hardware-validated detection
on live LiDAR rate anomalies, ground-truth fault injection at ~1.8 s
end-to-end, and the Trial 8 (2026-04-23) closed-loop run (30 anomalies, 14 hints, 14
audited actions, 3,064 zero-twist commands in a 7m19s bag).

Validation covers the trials above; continuous field deployment, multi-day stability,
and physical actuation closure from steady walking are outside that evidence.
`/helix/cmd_vel` had zero downstream subscribers in Trial 8 (2026-04-23). The motion
arbitration path (`helix_arbiter` + `helix_go2_sport_sink`) is closed in software and
verified off-robot; the bounded hardware procedure is
[`docs/HW_MOTION_TEST.md`](docs/HW_MOTION_TEST.md).

On 2026-10-17 the native profile (`helix_native.launch.py`) ran on the Orin against
the live GO2 graph (10-minute non-actuating cost run plus armed stop-command trials
with injected faults). Its stop chain passes against a simulated GO2 and reached the
real GO2 controller, while a stop from steady walking remains unverified. The evidence
split is in [`docs/NATIVE_RUNTIME.md`](docs/NATIVE_RUNTIME.md) and
[`docs/EVIDENCE_AUDIT.md`](docs/EVIDENCE_AUDIT.md).

Full evidence: [`docs/GO2_HARDWARE_EVIDENCE.md`](docs/GO2_HARDWARE_EVIDENCE.md).
Limitations: [`docs/LIMITATIONS.md`](docs/LIMITATIONS.md).
