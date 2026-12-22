# Stop enforcement: pass criteria fixed before the comparison

Software only: real processes, the real `twist_mux` 4.3.0, stand-ins for navigation, supervisor and driver. Injected
faults. No robot, and nothing here can show that a robot stops.

**Question.** With identical faults, does the driver still receive motion after a stop, or after a process that the stop
depends on has failed? How long does the stop take, and what does it cost when nothing is wrong?

**Arms.** `main`: HELIX v1, zeros through `twist_mux` at a higher priority. `lock`: v3, `/helix/stop` as a `twist_mux`
lock. `gate`: `lock` plus `helix_gate` and `helix_gate_watch`.

**Faults, expected outcome and time limit of every case:** `eval/gate/cases.py`. The limits are the sum of the timeouts
involved plus 0.25 s. **Judged by** `judge()` in `eval/gate/matrix.py`, from the log of the driver stand-in, for two
drivers: one that keeps the last velocity for ever, one that goes to zero after 0.5 s.

**Runs.** 3 per case, arm and middleware (Fast DDS over UDP, Cyclone DDS; Fast DDS over shared memory for the clock and
no-fault cases), in random order, 3 at a time, on a shared and busy desktop. Then 5 runs of 60 s without a fault per arm
and middleware.

**The `gate` arm passes if**, in every covered case and with both drivers,
1. no run has unintended motion after the time limit,
2. no command older than 0.6 s is acted on where motion is allowed,
3. after the fault is repaired the robot stays still while navigation still commands motion, a release is refused, and a
   neutral command plus a release brings motion back,
4. the 60 s runs without a fault latch in no run.

Every failed run is listed, whatever its cause, including a slow machine. A run that never reaches steady driving is
repeated up to two times and counted. The three cases marked NOT COVERED are expected to fail and are not part of the
criterion. The baselines have no criterion: their numbers are the comparison.

**Known before fixing this.** Single trial runs of most cases had been used to debug the harness.

## Second version, before any run that counts

A first comparison (commit `dc113bc`, planned with 5 runs per cell) was stopped after 178 of 1445 runs and discarded. All 66 of
its finished runs of the `gate` arm in covered cases had met the criteria, so what follows was not changed to turn a failure into a pass.
- **The clock emulation was wrong.** It missed `pthread_mutex_timedlock`, so contended locks inside Fast DDS timed out at once. That
  looks like a middleware fault and is not one. `eval/gate/clock_step_shim.c` covers all calls that the middlewares import, and a test checks both that and
  the duration of every wait. It is the shim of PR #15. **No real clock step was tested**, only the emulation.
- **Delivery stalls are now injected** by a relay that keeps messages back or loses them. They are attributed to nothing else.
- Cases added: supervisor alive but inactive, supervisor and gate restarted together, a recorder that subscribes.
- **The gate was changed** after one result: a restarted driver could receive motion for up to 0.15 s, until the ROS graph had named it. The gate now sends nothing
  while a reader of its output has no name.
- 3 runs per cell instead of 5, because there are more cases and the machine is shared.

## Third version, before the runs that are reported

The second comparison is complete: 1017 runs at commit `5029fd9`, results in commit `ad4c30c`. 374 of the 375 covered runs of the `gate` arm met the criteria, none had
unintended motion. In the one that did not, the release tool did not find the gate. It is superseded, not discarded, because the gate and the
release tool changed after it. Everything is run again, for all arms, with unchanged limits.
- **Frozen processes with waiting messages.** A defect found in another project: a process that wakes from a freeze handles the messages that waited for it before it looks at
  its timeouts, so old commands and heartbeats look new. The gate already latched on its own freeze. Seven cases were added in which gate, watcher, supervisor, mux and driver are frozen
  for longer than every timeout while the senders die. The gate now also ignores commands and "no stop" messages by the time at which they were *sent*,
  and its queues have depth 1, except for the stop signal.
- **The release tool** starts a new participant when it finds no gate.
- All new cases of the `gate` arm were tried once or twice to debug them, and passed.
