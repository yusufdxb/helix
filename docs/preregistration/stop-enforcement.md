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

**Runs.** 5 per case, arm and middleware (Fast DDS over UDP, Cyclone DDS; Fast DDS over shared memory for the clock and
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

**Known before fixing this.** Single trial runs of most cases, mainly of the `gate` arm, had been used to debug the harness. All met
the criteria except one, where the harness read the state of the dead gate. The criteria were not changed after them.
