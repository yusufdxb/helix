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

Two small additions would narrow it. Neither is part of HELIX, and together they
do not close it:

1. **A liveness lock in `twist_mux`**: RECOVER publishes `false` on a `Bool` lock
   topic with a 0.5 s timeout and a priority between nav (50) and HELIX (100).
   When the messages stop, the lock masks nav. In a trial with the unmodified
   `twist_mux`, nav did not drive after RECOVER was killed (6 of 6 runs). But:
   - after a restart RECOVER publishes again and does not know about the hold, so
     nav drives again (4 of 4 runs in review);
   - the stop thread itself would have to feed it, or it shows that the process
     is alive while no zeros are sent;
   - it blocks nav whenever RECOVER is inactive, which is the launch default;
   - it uses the wall clock, like the rest of `twist_mux`.
2. **A deadman in the last process before the robot**, on a monotonic clock:
   without a fresh `/cmd_vel` for 0.5 s it sends a stop. It covers silence only,
   not nav driving again.

Closing the gap needs a stop that is latched outside RECOVER, close to the
driver. That is the v3 work on independent stop enforcement
([#18](https://github.com/yusufdxb/helix/pull/18)).

## Clock steps

The same scenario ran with real `clock_settime()` steps in a virtual machine
([`results/clock_step_transport_vm.json`](../results/clock_step_transport_vm.json))
and with steps emulated by `clock_step_shim.c`
([`results/clock_step_transport.json`](../results/clock_step_transport.json)).
15 steps of 30 s in each 31 s run, 3 runs each, longest gap in the zeros at an
observer:

| | Real steps | Emulated steps |
|---|---|---|
| CycloneDDS, back, plain steady timers | **30.0 s in every run** (to the end) | 30.0 s in every run |
| CycloneDDS, back, HELIX's threads | 0.066 s | 0.057 s |
| CycloneDDS, forward, HELIX's threads | 0.065 s | 0.054 s |
| FastDDS, back, plain steady timers | 0.074 s | 0.056 s |
| FastDDS, back, HELIX's threads | 0.063 s | 0.055 s |
| FastDDS, forward, HELIX's threads | 0.069 s | 0.055 s |

- **The CycloneDDS stall is real.** A step back freezes an idle node until its
  next message. This is what the stop thread and the timer threads are for.
- **These runs were too short to show a second CycloneDDS effect.** After a step back
  of 3 s or more, processes can lose each other for about 6 s, starting about 1 to
  7 s plus the size of the step after it, with or without HELIX. RECOVER publishes on, but the stop does not arrive.
  HELIX does not prevent this; a longer CycloneDDS lease might, see
  [LIMITATIONS.md](LIMITATIONS.md).
- **FastDDS showed no stall**, with shared memory on and 0 port rebuilds. An
  earlier emulation suggested otherwise. It missed one call,
  `pthread_mutex_timedlock()`, so FastDDS's locks timed out at once and it
  rebuilt healthy ports. Conclusions drawn from it are withdrawn.
- **The 0.52 s gap** seen once in testing came from a run with the same omission,
  which produces gaps of up to 0.51 s when put back. That is the likely cause. It
  is not proven, because that run kept no log.
- **One virtual machine run was discarded** and is not in the results. In its last
  condition (CycloneDDS, back, plain timers) the observer froze too, so the
  observer was changed and everything was run again. The discarded run had one
  FastDDS port rebuild, with steps forward, and no gap over 0.12 s in the
  conditions it completed.
- The real steps were made in a virtual machine, not on a robot or a Jetson.

## CPU load

Both results files record how long the publishing thread, and all threads of the
observer together, waited for a CPU during the longest gap. In the runs with
HELIX's threads and two busy loops on the same two CPUs, the publishing thread
waited at most 0.009 s, and its longest pause was 0.064 s. After 0.5 s `twist_mux`
drops HELIX. Heavier load is untested. Real-time priority or reserved CPUs for
RECOVER, `twist_mux` and the driver would reduce the risk; only a deadman bounds
it.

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
6. During a hold, step the Orin's clock 30 s back. Watch for at least 60 s: a loss
   of about 6 s is expected some 30 s after the step. Record whether zeros keep
   arriving at the driver and what the robot does.
7. Repeat 4 and 6 with the full onboard load, recording each process's CPU wait
   time.
8. Repeat 2, 4 and 5 once a deadman and a liveness lock exist.

## Regenerate

```bash
python3 scripts/stop_chain_faults.py --out results/stop_chain_faults.json
python3 scripts/clock_step_transport.py --out results/clock_step_transport.json
scripts/clock_step_vm.sh results/clock_step_transport_vm.json
VM_COMMAND="python3 scripts/cyclonedds_step_repro.py --real-clock --out /share/result.json" \
    scripts/clock_step_vm.sh results/cyclonedds_step_repro_vm.json
```

## Evidence in software, summary

No robot was involved in any of this.

- **Faults injected into the stop path**, using real processes, the real `twist_mux`, and stand-ins for navigation and the driver ([data](../results/stop_chain_faults.json)):
  - Recovery node killed during a stop: navigation drove again after about 0.5 s, in 6 of 6 runs. Restarting the node did not help, because it does not remember the hold.
  - Recovery node frozen for 3 s: navigation drove until it woke up, in 6 of 6 runs.
  - `twist_mux` killed during a stop: its output went silent. What the GO2's driver does then is unknown.
- **Clock steps.** With CycloneDDS, the middleware on the robot, setting the clock back 30 s stalls an idle node. With ordinary timers a held stop then went silent for the remaining 30 s, in 3 of 3 runs. HELIX now publishes the stop from its own thread on a monotonic clock, and the longest gap at a receiver was 0.066 s. FastDDS did not stall. These runs lasted 31 s, too short to show a second effect of CycloneDDS: processes can lose each other for about 6 s, starting about 1 to 7 s plus the size of the step after it. This is possible from a step of 3 s, likely from 5 s, and not certain ([data](../results/cyclonedds_step_repro_vm.json)). The stop is still published in that time but may not arrive, and HELIX does not prevent it. All clock steps were real, in a virtual machine, not on a robot ([data](../results/clock_step_transport_vm.json)).
- **Detector.** On recorded GO2 data with 62 synthetic faults of each kind, the shipped settings catch every topic that goes silent but only 1 of 62 sustained 10-sigma shifts: the fault fills the window it is compared with. Other settings catch 60 of 62 and are not yet the default ([analysis](../analysis/README.md)).
