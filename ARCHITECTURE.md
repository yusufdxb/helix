# HELIX Architecture

HELIX is a four-tier fault monitoring layer for ROS 2 robots. It monitors the live
graph, classifies anomalies into recovery hints, applies a strict safety
envelope before any actuation, and produces operator-readable explanations.

The four tiers run as independent ROS 2 lifecycle nodes connected through
three HELIX topics:

| Tier | Package | Subscribes | Publishes |
|---|---|---|---|
| Sense | `helix_core`, `helix_sensing_cpp`, `helix_adapter` | live ROS 2 graph, `/helix/metrics` | `/helix/faults` (FaultEvent) |
| Diagnose | `helix_diagnosis` | `/helix/faults` | `/helix/recovery_hints` (RecoveryHint) |
| Recover | `helix_recovery` | `/helix/recovery_hints` | `/helix/cmd_vel` (Twist), `/helix/recovery_actions` (audit) |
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
- **R3.** A LOG_PATTERN fault at CRITICAL severity emits a STOP_AND_HOLD hint.
- **R4.** A CRASH fault emits a LOG_ONLY hint: it is logged, and nothing stops.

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

When holding a STOP, the node publishes a literal zero `Twist` to
`/helix/cmd_vel` at 20 Hz. The intended downstream is `twist_mux`, which
arbitrates HELIX (priority 100) against an operator joystick
(`/teleop/cmd_vel`, priority 200, which always wins) and the autonomy stack
(`/nav/cmd_vel`, priority 50). RESUME is exempt from cooldown so a safety
stop can never suppress its own release.

`auto_activate_recovery` is `false` by default in the bringup; recovery is
intentionally opt-in.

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
  Diagnose + Recover stack, plus an optional `twist_mux` with the canonical
  config at `src/helix_bringup/config/twist_mux.yaml`.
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

### Recovery is the only `cmd_vel` publisher

By design, only `helix_recovery` writes to `/helix/cmd_vel`. The intended
downstream is `twist_mux` arbitrating HELIX against teleop and the autonomy
stack. If this node crashes, `twist_mux` drops its input after 0.5 s and passes
on the next live input, so nav drives again. If every input is silent,
`twist_mux` is silent too: it only publishes when an input message arrives and
never sends zero by itself. Stopping then depends on the command timeout of the
robot's driver, which has not been verified on hardware.

RECOVER checks its own effect. With `mux_output_topic` set (the closed-loop
launch file does this when it starts `twist_mux`), it raises an error-level
`NETWORK` fault if no zero comes out of the mux within
`mux_output_timeout_seconds` (0.5) of a hold, and every 5 s while that lasts.
An operator override through `/teleop/cmd_vel` raises it too, because the stop
is not in effect. The fault neither starts nor extends a hold.

The check runs in the executor, not on the thread that publishes the stop. The
executor also watches that thread. If it has not worked for 0.5 s, because
publishing raises or blocks, RECOVER raises an error-level fault
(`stop_not_published`) and stops its heartbeat until the thread works again, so
the heartbeat monitor reports it as crashed.

This covers publishing the stop, not enforcing it. If RECOVER dies, nothing else
stops the robot. [docs/STOP_CHAIN.md](docs/STOP_CHAIN.md) lists every link from
RECOVER to the robot with what was tested. That a stop halts a real GO2 is
unverified.

### RESUME is exempt from cooldown

`SafetyEnvelope.evaluate` skips the cooldown check when the action is
`RESUME`, and a RESUME never writes a cooldown bucket. The cooldown exists
only to damp STOP_AND_HOLD flapping; a state-clearing release must not be
suppressible by the stop it is clearing. Regression tests cover this.

### Durations never use the wall clock

A robot's wall clock steps: NTP corrects it, or a board without an RTC battery
boots in the past. Cooldowns, timeouts, clear windows and timers therefore run
on the monotonic clock (`helix_core/timebase.py`). Message timestamps keep
their existing wall or ROS time. `tests/test_clock_usage.py` enforces this.

A steady timer is not enough on its own. CycloneDDS, the robot's RMW, waits
with an absolute wall-clock deadline, so a step back leaves an idle executor
asleep until a message arrives, for up to the size of the step. HELIX's Python
timers are therefore paced by a thread that wakes the executor.

RECOVER's zero `Twist` does not use the executor at all: a thread publishes it
at 20 Hz while a stop is held. It also ignores `use_sim_time`, so a paused or
missing `/clock` cannot interrupt a stop.

Under `use_sim_time`, DIAGNOSE's clear window and the periodic timers follow
`/clock`, and a looping bag's backward jump counts as zero elapsed time. SENSE's
gates and windows and RECOVER's cooldown stay on real time. So a bag must be
replayed at normal speed to reproduce live behaviour: replayed several times
faster, faults arrive less often than the clear window expects, and DIAGNOSE
alternates between STOP and RESUME during a live fault.

### After a freeze, a node does not trust its queue

A process that was frozen (SIGSTOP, a starved CPU) handles its message queue at
once when it runs again, and nothing tells how old those messages are. HELIX's
Python nodes and the C++ detector notice a pause of more than 0.25 s before they
handle anything queued (`spin()` in `helix_core/timebase.py`, `note_alive()` in
C++). For 3.5 s after it (`SETTLE_SEC`):

- RECOVER accepts every STOP whatever the cooldown. It defers a RESUME until the
  end and drops it if a STOP follows, so a queued stop cannot be lost.
- DIAGNOSE restarts its clear window.
- The detectors do not count frozen time as part of an anomaly.
- The rate monitor publishes nothing until it has seen a full new window. The pose
  monitor waits for new poses. Silence is still reported as stale.
- The heartbeat monitor shows nodes as unknown, and calls one crashed only after
  3.5 s of silence.

A node frozen for longer than its timeout logs an error and raises a `NETWORK`
fault, `not_running`.

**Why not the messages' send times?** A first version used them. They would tell
at once that a queued message is old, which saves 2 to 5 s in reporting a dead
source. But they are wall time, often another computer's, and the offset between
two clocks is unknown at first and changes with every step. In
`test_two_clocks.py` (sources 100 s behind and ahead, stalls, clock steps) that
version sent 40 to 44 STOP hints for healthy sources; this one sends none
([`results/two_clocks_comparison.json`](results/two_clocks_comparison.json)). The
price is a longer hold after a freeze, and with pauses that keep coming, a hold
that lasts until they stop. What would justify going back: synchronised clocks
that are themselves monitored.

## Hardware Validation Boundary

Eight on-robot trials on a Unitree GO2 with a Jetson Orin NX (2026-04-03 to
2026-04-23) cover persistent Jetson deployment, fault reports
on live LiDAR rate changes of unknown cause, an injected error log detected within
about 2 s (a covered LiDAR and an unplugged microphone were missed), and the Trial 8 (2026-04-23) closed-loop run (30 anomalies, 14 hints, 14
audited actions, 3,064 zero-twist commands in a 7m19s bag).

Validation covers the trials above; continuous field deployment, multi-day stability,
and physical actuation closure are outside that evidence. `/helix/cmd_vel` had zero downstream
subscribers in Trial 8 (2026-04-23); wiring it through `twist_mux` on the robot is the
next milestone.

Full evidence: [`docs/GO2_HARDWARE_EVIDENCE.md`](docs/GO2_HARDWARE_EVIDENCE.md).
Limitations: [`docs/LIMITATIONS.md`](docs/LIMITATIONS.md).
