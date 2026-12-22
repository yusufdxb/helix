# Stop enforcement that does not depend on HELIX

`helix_gate` is the last process before the robot's driver. `helix_gate_watch` watches it and can only stop. Together they
keep motion commands from the driver unless HELIX, the watcher and the command stream are all alive and no stop is latched.

**Everything here was tested in software, with stand-ins for navigation, supervisor and driver. No robot was involved,
and nothing here is a hardware safety claim.** It does not replace the physical emergency stop or a person holding the
remote control, and it must not be used as a reason to do without them.

```
navigation ─┐                                       ┌─ /helix_gate/state ─> helix_gate_watch ─┐ stops only
teleop ─────┴─> twist_mux ─> /cmd_vel_in ─> helix_gate ─> /cmd_vel ─> driver <────────────────┘
helix_healer ──────────────> /helix/stop ──────^  ^────── /helix_gate/watch ── helix_gate_watch
```

## What the GO2 does when commands end

The design depends on this, so it was looked up before anything was built.

| Question | Answer | Kind of evidence |
|---|---|---|
| Does the vendor's client code time out? | No. `Move(vx, vy, vyaw)` (api 1008) sends one request without a duration. The request message has no field for one. The vendor's C++ example repeats `Move` in its control loop, the Python example sends it once; both stop with `StopMove` (1003). `SetTimeout` in the SDK is the time to wait for a *reply*. | Source: `unitree_sdk2` e4b2c08, `unitree_sdk2_python` 814556d, `unitree_ros2` 5204e6e |
| Does another Unitree robot have one? | The G1's `SetVelocity` carries a `duration`, 1 s by default, or 864000 s for continuous motion. The GO2's `Move` has no such field, so this says nothing about the GO2. | Source: `g1_loco_client.hpp` |
| Does the common ROS driver time out? | No. `go2_ros2_sdk` sends one `Move` per `/cmd_vel_out` message, has no timer, and **drops a message whose x, y and yaw are all zero**. A zero `Twist` therefore never becomes a stop: to this driver zero and silence are the same. | Source: `go2_ros2_sdk` b440609, `robot_control_service.py`, `handle_cmd_vel` |
| Does the vendor document a timeout? | Not found. The vendor's documentation site could not be read by script, so this is open, not a "no". | Unknown |
| Do this repository's recordings show it? | No. In all four trials with motion the first `StopMove` followed the last `Move` within 0.014 to 0.051 s (`python3 eval/gate/last_move.py`). The robot was never left without a command. | Recorded, 2026-10-17 |
| Does the robot stop by itself? | **Unknown.** To be measured, see January below. | |

Consequences: assume the robot keeps the last velocity; send an explicit stop, not only silence; and with a GO2 send
`StopMove` itself (`output_type:=unitree_sport`), because `go2_ros2_sdk` would swallow the gate's zero `Twist`.

## Rules

The gate passes a command only while **all** of this holds:

| Condition | Time limit | When it fails |
|---|---|---|
| `/helix/stop` says `false`, from the same publisher as before | 0.5 s | latched |
| the watcher is alive, and has not had to step in | 0.5 s | latched |
| the gate itself was running | 0.3 s | latched: what waited in its queues has an unknown age |
| the driver receives, and is the same one (`driver_node`) | checked every 0.2 s | latched |
| commands are finite numbers and come from one publisher | | latched |
| commands arrive as a stream | 0.3 s | closed, opens by itself on a new stream |

- **Messages are judged by when they were sent**, from the stamp of the sender's middleware. The time of the callback, or of reception, would not do: a frozen process
  also freezes its middleware, and on waking everything that waited looks new. A command older than 0.3 s and a "no stop" older than 0.5 s are ignored; a "stop" always counts.
  Both ends read the same clock, so a clock step spoils only what is under way at that moment. Senders on another computer need synchronised clocks, or the gate stays shut.
- **Queues have depth 1**, except for the stop signal: there a "stop" must not be overwritten by a later "no stop" before it was read.
- **It starts latched.** So a restart can never release a stop, and there is no latch file that could be lost or deleted.
- **Silence of the command stream does not latch.** Planners fall silent after every goal, and a gate that asked for a release
  each time would soon be switched off. It takes 3 commands over 0.1 s to open again, so a backlog that arrives at once does not.
- **On closing it sends stops** at 20 Hz for 1 s, again to a driver that connects later, and then nothing. Endless `StopMove`
  requests would fight a person who takes over with the robot's own remote control.
- **If the gate dies or freezes**, the watcher sends the stops 0.3 s after the last heartbeat. A gate that was frozen latches when it
  wakes, before it reads its queues. If the watcher dies, the gate latches. Neither failure goes unnoticed while driving.
- **Time** is `CLOCK_BOOTTIME`: it never steps, and it counts the time a computer was suspended. Both processes poll with `take()`
  and use no executor, because Cyclone DDS 0.10 sleeps through a step back of the wall clock.
- **One instance** of each per output on a computer. The kernel holds the name and frees it when the process dies. Two gates share no state: there is none on disk, and a
  successor is latched whatever its predecessor was. Containers with separate network namespaces do not see each other's names: run one gate.
- **Two supervisors** can never be released: the gate latches when the publisher changes. If one of them dies, the other's "no stop" does not open the gate.
- **"Latched" says that the gate passes nothing. It does not say that the robot stopped.** The gate has no odometry, and a connected, silent driver is not evidence. HELIX's
  monitor judges that from the robot's sensors.
- **Heartbeats come from the loop that does the work.** The gate's and the watcher's are sent by the same loop that sends the stops, not by a
  timer or a second thread, so they cannot go on while the work has ended.
- **An inactive supervisor is a dead one.** A HELIX that runs but publishes no `/helix/stop` (an observing healer, an inactive lifecycle
  node) keeps the gate latched from the start, and latches it if it goes quiet while driving.
- **A reader without a name gets no motion.** When something new subscribes to the output, commands wait until the ROS graph says who it is. A
  recorder does not disturb driving, a new instance of `driver_node` latches.
- **Limits are read once.** NaN, infinite and out-of-range values refuse to start, and there is no parameter service.

### Releasing

`ros2 run helix_gate helix_gate_release` shows the causes, asks, and calls `/helix_gate/release` with the token it showed.

- The token changes with every new cause and every restart, and works once. A repeated or late release, or one for a stop the
  operator has not seen, is refused.
- It is refused until everything above has been well for 0.5 s, **and while anything still commands motion.** A release permits
  motion, it must not start it. Cancel the goal, release, send a new goal.
- A `SAFE_STOP` of HELIX must be released in HELIX first ([command_safety.md](command_safety.md)); then the gate.
- The token is not a password. Anyone on the ROS graph can call the service. Access control needs SROS 2.

**The person has priority.** `/helix_gate/stop` (`std_srvs/Trigger`) latches at once. The remote control and the physical stop do
not pass through the gate. Driving by ROS teleop does, and is blocked like any other command: with HELIX dead, use the remote.

## Interface

| | Name | Type |
|---|---|---|
| in | `input`, default `/cmd_vel_in` | `geometry_msgs/Twist`, any QoS, at least 10 Hz |
| in | `/helix/stop` | `std_msgs/Bool`, reliable, at least 5 Hz. `true`, or silence, means stop |
| out | `output`, default `/cmd_vel` | `Twist`; or `unitree_api/Request` with `output_type:=unitree_sport`: `Move` and `StopMove` only, never `Damp` |
| out | `/helix_gate/state`, `/helix_gate/watch` | `helix_msgs/GateState`, `GateWatch` |
| service | `/helix_gate/release`, `/helix_gate/stop` | `helix_msgs/ReleaseStop`, `std_srvs/Trigger` |

Any supervisor that sends the `Bool` heartbeat can be used in place of HELIX. An *observing* HELIX, as in `go2_orin.spec`, sends none, so the
gate can never be released with it: a GO2 needs an acting supervisor before it can use this. `Gate`, `Watch` and `StopBurst` in `gate.hpp` have no ROS
dependency.

```bash
ros2 launch helix_gate gate.launch.py driver_node:=your_driver   # and twist_mux with -r cmd_vel_out:=/cmd_vel_in
```

Start the gate and the watcher from separate services on a robot. Do not let the healer manage either: they must outlive it.
In a healer spec use `command /cmd_vel_in twist_mux`, not `/cmd_vel`: the watcher is a second, intended publisher there.

## Decision record

**Chosen:** two small processes, a gate and a watcher that can only stop.

| Alternative | Why not |
|---|---|
| A liveness lock in `twist_mux` (v3 before this) | It stops by silence, and with a driver that keeps the last command the robot never stops. It opens again by itself when HELIX returns. Nothing notices when the mux dies. Its timeouts use the wall clock. |
| Inside the driver | Best place in principle: no hop, and it dies with the driver. But this repository has no driver, and `go2_ros2_sdk` and the robot's firmware are other people's code. With `output_type:=unitree_sport` the gate *is* the driver's velocity path. |
| The gate alone | If it dies, a driver that keeps the last command moves for ever. An automatic restart helps only when something restarts it, and not at all against a freeze. |
| Only a watchdog on `/cmd_vel` | Covers silence, but not a stop that is released because HELIX has gone. |
| Release by itself when HELIX is healthy again | It is the failure this work is meant to remove. |
| A new heartbeat with sequence number and time stamp | Not needed. The middleware already sends the writer's id and the time of sending. |
| Real-time priority inside the gate | Left to the service file. It shortens stalls and does not bound them. |

**What would replace it:** a driver, or firmware, with a verified command timeout and a latched stop of its own.

## What this does not cover

- **Fresh connections after the clock was stepped back** with Cyclone DDS can fail (above). A restarted HELIX or driver may then not be seen, and the
  gate stays shut. Set the clock before starting the stack.
- **The whole computer:** kernel hang, power loss, suspend. Gate and watcher stop together. Only the robot itself, or a person, can act.
- **Gate and watcher starved or frozen at the same moment.** Measured: the robot keeps its last command until they run again.
- **Everything after the gate:** a dead driver, the network to the robot, the robot's own controller. The gate notices a missing driver only after
  DDS has given it up, which takes seconds, and then has nobody to tell.
- **A stop that is lost after the gate.** The stops are repeated for 1 s. If a path that stays connected swallows everything for longer than that, the
  robot keeps its last command although the gate is latched (measured, case "nothing reaches the driver"). Repeating for ever would
  close this and would fight the remote control; check 3 below decides.
- **Another publisher on the driver's topic.** On a GO2 the robot has several of its own on `/api/sport/request`. The gate can only close itself.
- **Old commands that some process sends again at a normal rate.** They were sent just now, so they look new.
- **A supervisor that is alive and wrong.** `false` is believed.
- **Delay before the last sender.** `twist_mux` sends a new message for each it receives, so the gate sees the age since the mux, not since navigation.
- **Commands that are fresh and dangerous.** The gate checks no speed limits and no obstacles.

## Before and after, under identical faults

Software, injected faults, real processes and the real `twist_mux` 4.3.0; navigation, supervisor and driver are stand-ins. Criteria and time limits were
[fixed first](../preregistration/stop-enforcement.md). 1083 runs at commit `27ba0ea`: 3 per case, architecture and middleware (Fast DDS, Cyclone DDS), on a loaded desktop.

`main` is HELIX v1, zeros through the mux. `lock` is v3 before this, `/helix/stop` as a mux lock. Navigation wants to drive throughout.
Two drivers: **hold** keeps the last command for ever, **deadman** goes to zero after 0.5 s. Worst run of each cell:

| Fault | main, hold | main, deadman | lock, hold | lock, deadman | gate, both drivers |
|---|---|---|---|---|---|
| Stop requested, no fault | 0.00 s | 0.00 s | never stops | 0.47 s | 0.01 s |
| During a stop, HELIX killed | drives again | drives again | never stops | 0.47 s | 0.01 s, stays |
| ... HELIX restarted, stop forgotten | drives again | drives again | never stops | drives again | 0.01 s, stays |
| ... HELIX alive but inactive | drives again | drives again | never stops | 0.48 s | 0.01 s, stays |
| ... HELIX, gate and watcher restarted | - | - | - | - | 0.01 s, stays |
| Driving, HELIX killed | never stops | never stops | never stops | 0.92 s | 0.47 s, stays |
| Driving, HELIX restarted | never stops | never stops | never stops | drives again | 0.51 s, stays |
| Driving, navigation killed | never stops | 0.49 s | never stops | 0.47 s | 0.31 s |
| ... and 50 old commands arrive | never stops | drives again | never stops | drives again | 0.28 s, stays |
| ... while `twist_mux` is frozen for 2 s | never stops | drives again | never stops | 0.47 s | 0.28 s, stays |
| Driving, `twist_mux` killed | never stops | 0.47 s | never stops | 0.47 s | 0.29 s |
| Driving, the stop signal is kept back 2 s | 2.01 s | 2.01 s | never stops | 0.92 s | 0.49 s |
| Driving, gate killed / frozen | - | - | - | - | 0.31 s, stays |
| Driving, gate frozen, navigation and HELIX die | - | - | - | - | 0.31 s, stays |
| Driving, watcher killed / frozen | - | - | - | - | 0.50 s, stays |
| Driving, driver restarted | drives on | drives on | drives on | drives on | 0.03 s, stays |

"Never" means until the run ended, 4.5 to 5.5 s later. "Stays" means no motion until a release, with navigation still commanding. "Never stops" in the `lock, hold` column has one cause: a locked
mux is silent, and this driver ignores silence. All cases: [`eval/gate/results/report.md`](../../eval/gate/results/report.md).

- **All 417 covered runs of the `gate` arm met the criteria**, with both drivers, including the recovery: no motion before a release, a release refused while navigation commands motion, and
  motion after a neutral command and a release. Most baseline failures above are repeated in all 6 runs of their case. The baselines were not designed for these criteria: the 0.35 s allowed for a stop
  is shorter than a 0.5 s deadman, so read the table, not a pass count, for them.
- **Oldest command acted on** where driving was allowed: 0.31 s after a failure of navigation or the mux, against 2.2 s in the same cases with the hold driver before.
- **Two supervisors**, of which the one that asked for the stop dies while the other says "no stop" (added later, 6 runs per architecture, [`report_two_supervisors.md`](../../eval/gate/results/report_two_supervisors.md)):
  `main` drives again, `lock` drives again or never stops, the gate stays shut.
- **A driver that wakes from a freeze** first works through its own queue. It acted on an old command for under 0.01 s before it reached the stop. The gate cannot prevent that.
- **An earlier complete comparison missed the criterion in one of 375 runs** (commit `ad4c30c`): after six steps back of the clock with Cyclone DDS the release
  tool did not find the gate. The robot stood still. Repeated alone it happened in 2 of 24 runs. Waiting longer did not help, a new process did, so the tool now makes a new participant
  every 10 s: 0 of 60 runs, and 0 of 9 in the comparison above (`release_after_steps_*.jsonl.gz`). Why Cyclone DDS does this was not established.
- **No middleware or clock caused a leak or a false stop.** No latch occurred in these cases. Clock steps are emulated for the test processes (`eval/gate/clock_step_shim.c`, checked by a test);
  **no real clock was stepped.** Delivery stalls are made by a relay. No natural middleware stall was seen or is claimed.
- **Starvation was mild.** One CPU shared with 20 busy loops, and stalls of 200 ms: Linux still ran these mostly idle processes in time.

### What it costs

5 runs of 60 s without a fault per architecture and middleware ([`report_normal.md`](../../eval/gate/results/report_normal.md)):

| | main | lock | gate |
|---|---|---|---|
| Command latency, navigation to driver, median | 1.2 to 1.5 ms | 1.1 to 1.2 ms | 3.6 to 5.3 ms |
| ... worst | 15.0 ms | 14.1 ms | 21.4 ms |
| CPU, gate and watcher, % of one desktop core | - | - | 0.53 and 0.30 |
| False stops in 15 min of driving | 0 | 0 | 0 |

Every fault case in which driving stays allowed also ran without a latch (87 runs). 15 min on a desktop say little about hours on a robot computer. The price that
users will notice is another one: a release after every start, and after every restart of HELIX, the gate or the driver.

```bash
python3 eval/gate/matrix.py --out matrix.jsonl --repeat 3                                      # about 45 min
python3 eval/gate/matrix.py --out normal.jsonl --repeat 5 --case "cruise, no fault" --length 60
python3 eval/gate/matrix.py --out two.jsonl --repeat 3 --case "second supervisor"
python3 eval/gate/report.py eval/gate/results/matrix.jsonl.gz                                  # regenerates report.md
```

## Other projects

Nothing was changed in them.

**GROOT.** Fits where it commands body velocity. It would send its `Twist` to `/cmd_vel_in`, or use `output_type:=unitree_sport` in place of its bridge's
`Move` path, and its supervisor would send the `Bool` heartbeat. What does not fit: postures and other sport requests (sit, stand, turn by angle)
do not pass a `Twist` gate, and must either be refused while latched by the bridge itself or get a gate of their own. Its bridge would also have to stop sending
`Move` directly, or there are two writers.

**Phoenix.** The core could be reused, the node cannot. Phoenix commands joints (`LowCmd`). There, zero is not a safe state: zero gains let
the robot fall, a held pose can be wrong in the middle of a step, and silence leaves the motors to the firmware. "Closed" would have to mean a controlled transition that depends on posture, computed at the
control rate, by a process that has the joint state. That is what its own actuator gate is for. What it could adopt is the latching: a start in the closed state, a release bound to
the current stop, and a second process that notices when the last one before the robot has died.

## Hardware checks for January

Robot on a stand or held safe first, then on the floor at low speed, a person at the remote. Stop with `StopMove`, never `Damp`.

1. **Does the GO2 stop by itself?** Send `Move` at 20 Hz, then nothing. Record commands and odometry until it rests. At least 10 runs, two speeds, forward and turning. This decides what
   the uncovered cases above mean.
2. The same after killing the bridge or driver, and after pulling the network.
3. `StopMove` during a walk: time and distance to rest, 10 runs. Then once more after a second of repeated `StopMove`: does the remote take over at once?
4. The gate in dry run on the robot's computer with the full load: latches per hour, longest pause, latency.
5. With the gate live: kill and freeze HELIX, `twist_mux`, navigation, the gate and the watcher while walking. Compare with the table.
6. Which node name and how many readers does the sport topic have, and does the gate see them come and go?

