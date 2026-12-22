# The stop chain: what is tested, and what is not

HELIX makes two separate claims about a stop, and they must not be mixed up:

- **Publisher continuity**: while a stop is held, RECOVER keeps sending zero
  velocity at 20 Hz. Tested in software.
- **Stop enforcement**: whatever drives the robot receives those zeros and acts
  on them. **Not verified.** Parts of the path are tested in software with
  stand-ins; the robot end has never been tested.

**Nothing here is a hardware safety claim.** Do not rely on HELIX to stop a robot.

## Every link

| # | Link | Status |
|---|---|---|
| 1 | RECOVER's stop thread calls `publish()` | Software: clock steps, CPU load, no `/clock`, publisher that raises or blocks |
| 2 | RECOVER to `twist_mux` over `/helix/cmd_vel` | Software: one computer, FastDDS and CycloneDDS. The robot's network setup needs the robot |
| 3 | `twist_mux` arbitration | Software, with the real `twist_mux` 4.3.0. Known defect after a clock step, see [LIMITATIONS.md](LIMITATIONS.md) |
| 4 | `twist_mux` to the driver over `/cmd_vel` | Software, with a stand-in for the driver |
| 5 | Driver turns `/cmd_vel` into sport-mode requests | The driver is not in this repository. Its behaviour when `/cmd_vel` goes silent is unknown. Needs the robot |
| 6 | GO2 sport service and motion controller act on the request | Needs the robot |

## Delivery under load

Two CPUs shared with two busy loops, a stand-in nav node commanding 0.3 m/s
throughout, 3 runs per RMW, 8.7 s of hold per run. Source:
[`results/stop_chain_faults.json`](../results/stop_chain_faults.json).

| | FastDDS | CycloneDDS |
|---|---|---|
| Longest gap in the zeros at the driver stand-in | 0.141 s | 0.063 s |
| Publish to driver stand-in, median / worst | 0.9 to 1.1 ms / 11.2 ms | 1.1 ms / 13.4 ms |
| STOP hint to first zero at the driver stand-in | 62 to 98 ms | 70 to 101 ms |

The 0.141 s gap was a pause in publishing of the same length.

## What a driver would do when something fails

"Hold-last" is a driver that keeps the last command. "Deadman" is one that goes
to zero after 0.5 s without a command. Which one the GO2 path resembles is
unknown. All 3 runs per RMW agreed unless noted.

| Failure | Hold-last driver | Deadman driver |
|---|---|---|
| During a stop, RECOVER is killed | **drives again after 0.5 s, for as long as nav commands it** | **the same** |
| ... and is restarted | **the same**: the new process does not know about the hold | **the same** |
| During a stop, RECOVER freezes for 3 s | **drives from 0.5 s until it resumes** | **the same** |
| During a stop, `twist_mux` is killed | stays stopped, `/cmd_vel` is silent | stays stopped |
| During a stop, `twist_mux` is restarted or freezes for 3 s | nav's command can slip through for up to 0.03 s (3 of 12 runs) | the same |
| During a stop, nav is killed | stays stopped | stays stopped |
| While driving, nav is killed or freezes | **keeps the last velocity without limit** | stops after 0.5 s |
| While driving, `twist_mux` is killed, then a stop is requested | **keeps the last velocity; the stop never arrives** | stopped after 0.5 s |

If `twist_mux` freezes, RECOVER can be affected too: in 1 of 3 FastDDS runs its
publisher stalled for more than a second. RECOVER reported it.

## Nothing outside RECOVER stops the robot

The heartbeat monitor noticed a dead or frozen RECOVER after 1.3 to 1.8 s and
raised `CRASH`. DIAGNOSE maps that to `LOG_ONLY`. **No component then stops the
robot, and nav drives it.** This gap was there before and is still open.

The smallest addition that closes it in software has two parts, both needed:

1. **A liveness lock in `twist_mux`.** RECOVER publishes `false` on a `Bool` lock
   topic with a 0.5 s timeout and a priority between nav (50) and HELIX (100).
   When the messages stop, the lock expires and masks nav. Tried with the
   unmodified `twist_mux`: nav did not drive after RECOVER was killed, in 6 of 6
   runs. It is not enabled. The lock also uses the wall clock, so it shares
   `twist_mux`'s clock-step defect.
2. **A deadman in the last process before the robot**, on a monotonic clock:
   without a fresh `/cmd_vel` for 0.5 s it sends a stop. It covers the failures
   that leave `/cmd_vel` silent.

## The 0.52 s gap

One test run showed 0.52 s without a zero at the observer. That run kept no
publisher log, so its own cause cannot be proven afterwards. The same gap was
then reproduced with logs on both sides
([`results/clock_step_transport.json`](../results/clock_step_transport.json)):

| 45 steps of 30 s in 3 runs | Longest publish pause | Longest delivery gap | Gaps over 0.12 s |
|---|---|---|---|
| FastDDS, back | 0.066 s | **1.852 s** | 44 (8 over 0.5 s) |
| FastDDS, back, shared memory off | 0.066 s | 0.070 s | 0 |
| FastDDS, forward | 0.061 s | 0.063 s | 0 |
| CycloneDDS, back | 0.060 s | 0.061 s | 0 |
| CycloneDDS, forward | 0.163 s | 0.166 s | 1 |

- **The gap is in transport.** RECOVER kept publishing and the observer was
  running. FastDDS replaced its shared-memory ports during all 44 gaps. Without a
  step back it never did.
- **The cause is FastDDS's use of the wall clock.** Its source keeps the time of
  the last port health check, and the deadline of the listener's wait, on the
  wall clock in shared memory. A step back disturbs both, and a healthy port is
  taken for dead and replaced.
- **It is not CPU starvation**, so real-time priority would not fix it.
- **It is not fixed.** It is a FastDDS defect. CycloneDDS, the robot's RMW, did
  not show it. With FastDDS, turn shared memory off or never step the clock.

The steps are emulated for these processes; no real clock was stepped.

CPU starvation is a separate risk on a loaded robot computer. The longest publish
pause here was 0.163 s, below the 0.5 s after which `twist_mux` drops HELIX.
Heavier load is untested. Real-time priority or reserved CPUs for RECOVER,
`twist_mux` and the driver would reduce it; only a deadman bounds it.

## Checks on the robot (January)

With the robot on a stand or held safe, an operator at the stop, and StopMove
(never Damp) as the way to stop:

1. Record which process turns `/cmd_vel` into sport requests, its version, and
   the RMW and transport settings of every process in the chain.
2. Command a low speed, then stop publishing `/cmd_vel`. Measure how long the
   robot keeps moving. This decides between "hold-last" and "deadman".
3. Repeat by killing, then freezing, the driver process itself.
4. Trigger a real STOP while nav commands motion. Measure the time from the
   fault to zero odometry velocity, and the longest gap in `/cmd_vel`.
5. During a hold, kill and freeze RECOVER, then `twist_mux`. Compare with the
   table above.
6. During a hold, step the Orin's clock 30 s back, then forward. Confirm that
   zeros keep arriving at the driver and that the robot stays still.
7. Repeat 4 and 6 with the full onboard load, recording each process's CPU wait
   time.
8. Repeat 2, 4 and 5 once a deadman and a liveness lock exist.

## Regenerate

```bash
python3 scripts/stop_chain_faults.py --out results/stop_chain_faults.json
python3 scripts/clock_step_transport.py --out results/clock_step_transport.json
```
