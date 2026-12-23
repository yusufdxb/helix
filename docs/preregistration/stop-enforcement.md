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

## Fourth version, after an independent review of `48e2efa`

The third comparison (1083 runs at `27ba0ea`, results in `5264d69`) is complete and superseded. The review found three blockers that it could not show: another gate hid the
death of this one, a release was accepted while a sender with a wrong clock commanded motion, and a restarted watcher did not stop a gate it had never heard. The gate changed in
behaviour, so everything is run again, for all arms, in a private network namespace.

**Changed criteria**
- Owner's rule: after a loss of authority nothing moves again without a deliberate release. A command stream that breaks off *in motion* therefore has to latch. Five cases that
  allowed fresh commands to go on (navigation or mux frozen or restarted, commands kept back) are now `never`.
- Where driving stays allowed, a latch of the gate is now a failure.
- A restarted driver has 1.0 s instead of 2.0 s, and must not receive a single command that asks for motion.
- **A restarted driver** cannot be stopped before the middleware has connected it to the gate. If that takes longer than the limit, 0.35 s from the
  connection count instead, and the time to connect is reported. Added after a trial pair in which Fast DDS needed 1.8 s to connect a restarted driver: the gate had latched 0.3 s after
  the fault and had nobody to tell. That gap is real and stays in the list of what is not covered.
- **One known exception, called a slip.** A gate that is frozen between its last look at the clock and the sending of a command sends that one command when it wakes, and
  the stop right after it. Up to 0.05 s of motion within 0.1 s of a wake-up of the gate is counted as a slip, reported, and not a failure. How often this happens is measured separately: 1500 freezes at random
  moments (`freeze_rate.py`). Prediction: under 1 %, never more than one command per freeze.

**New**
- Arm `sport`: the gate with Unitree requests as output, in every case of the gate. Any request other than Move and StopMove is a failure.
- Nine cases: the three blockers (the third in two forms), clocks that disagree in two ways, a goal that ends normally, and a last message that arrives late, for the supervisor and for navigation. The bound for a late message is twice the timeout.
- Two faults at once, `gate` arm: 200 pairs of the 22 single faults, once per middleware with different orders and gaps, 400 runs. Limits in `cases.pairs()`.

**Runs:** 3 per case, arm and middleware; 5 of 60 s without a fault; the pairs once per middleware; 1500 freezes. 4 at a time.

**Known before:** every case was tried once with the `sport` arm and Cyclone DDS, and a few pairs with Fast DDS, to debug them. All met the criteria except the one described above.

## After the fourth comparison: a stricter criterion for the watcher

Made **after** the independent review of `530767e` and after its results were known. The owner's rule is strict: when a required safety component dies, the robot stays stopped until a
person releases it. The gate tolerated a watcher that was replaced within 0.5 s. It now latches whenever another watcher process takes over.
- New `never` cases: the watcher is replaced after 0.25 s, while driving and during a stop. Limit while driving 0.75 s, as for a lost watcher.
- In the pairs, a replaced watcher now always counts as a loss. The four misses of the fourth comparison stay failures of the code at `39ce68b`; for two of them, a replaced watcher and a frozen driver, it
  let the robot go on.
- `driver_node` is now required.
- Three cases that are not covered were added, to show them: gate and watcher killed 0.17 s apart, a delay that grows slowly, and a release while navigation is frozen in motion.

**Run again:** every case with the watcher, every start-up order and driving without a fault, for `gate` and `sport`, 3 per middleware; all 400 pairs. The rest of the fourth comparison is not repeated: without a watcher fault the gate decides as before.
Each new case was tried once with Fast DDS.
