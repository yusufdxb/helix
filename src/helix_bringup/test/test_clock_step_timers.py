"""HELIX must keep working while the wall clock is stepped, under both RMWs.

Every node runs in its own process. They and an observer share one emulated wall
clock (clock_step_shim.c), which steps back, forward and back again.

Two claims are tested apart:
- publisher continuity: RECOVER keeps sending zeros, from its own log;
- delivery: another process receives them, and what the mux makes of them.
Neither says that a robot stops: no driver and no robot is involved.

The steps are emulated. scripts/clock_step_vm.sh runs the same scenario with real
steps in a virtual machine; docs/STOP_CHAIN.md compares the two.

Two things stalled before. rclpy timers on the node clock did not fire until
the clock caught up. And CycloneDDS, the robot's RMW, waits with an absolute
wall-clock deadline, so a step back froze a node until its next message.
"""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_prefix

HERE = Path(__file__).resolve().parent
# Ends a process with this one, so an interrupted test leaves none behind.
TIED = ["setpriv", "--pdeathsig", "KILL"]
SCENARIO = [sys.executable, str(HERE / "clock_step_scenario.py")]
MUX_YAML = HERE.parent / "config" / "twist_mux.yaml"
RMWS = ["rmw_fastrtps_cpp", "rmw_cyclonedds_cpp"]
STEP = 30.0

# Up to three runs of about 20 s each, see _run().
pytestmark = pytest.mark.timeout(180)

# Longest silence allowed. twist_mux drops an input after 0.5 s without a
# message, so a longer gap in the zeros would let nav drive during a stop.
PUBLISH_LIMIT = 0.5
LIMITS = {
    "zero": 0.5,
    "metric rate_hz/utlidar_cloud": 1.5,
    "beat helix_recovery_node": 1.0,
    "beat helix_diagnosis_node": 1.0,
    "beat helix_context_buffer": 1.0,
    "beat helix_topic_rate_monitor": 1.0,
    "beat helix_pose_drift_monitor": 1.0,
    "beat helix_json_state_parser": 1.0,
}


@pytest.fixture(scope="module", params=RMWS)
def rmw(request):
    try:
        get_package_prefix(request.param)
        get_package_prefix("twist_mux")
    except PackageNotFoundError as missing:
        if os.environ.get("CI"):
            raise
        pytest.skip(f"not installed: {missing}")
    return request.param


@pytest.fixture(scope="module")
def shim(tmp_path_factory):
    path = tmp_path_factory.mktemp("shim") / "clock_step_shim.so"
    subprocess.run(
        ["cc", "-shared", "-fPIC", "-o", str(path), str(HERE / "clock_step_shim.c"), "-ldl"],
        check=True)
    return path


def _run(rmw, shim, commands, **scenario):
    """Run commands under the stepped clock; return what the observer saw, in
    seconds from the moment every process was up and connected.

    A run in which the host stalled the observer measured the host, not HELIX.
    It is void and repeated. A gap in HELIX's output alone never is."""
    for _attempt in range(3):
        seen = _run_once(rmw, shim, commands, **scenario)
        stalls = seen.pop("observer stall")
        if not stalls:
            return seen
        print(f"void run: the observer itself stalled at {stalls}")
    pytest.fail("the host stalled the observer in 3 runs; nothing was measured")


def _run_once(rmw, shim, commands, **scenario):
    schedule = shim.with_name("schedule")
    schedule.write_bytes(bytes(4096))
    env = {**os.environ, "RMW_IMPLEMENTATION": rmw}
    env.pop("CYCLONEDDS_URI", None)
    env["ROS_LOCALHOST_ONLY"] = "1"
    stepped = {**env, "LD_PRELOAD": str(shim), "CLOCK_STEPS_FILE": str(schedule),
               "CLOCK_STEP_TRACE": str(shim.with_name("published"))}
    logs = [shim.with_name(f"process{i}.log") for i in range(len(commands))]
    procs = []
    for command, log in zip(commands, logs):
        with log.open("w") as out:
            procs.append(subprocess.Popen(
                [*TIED, *command], env=stepped, stdout=out, stderr=subprocess.STDOUT))
    try:
        done = subprocess.run(
            [*SCENARIO, "observe", json.dumps({"schedule": str(schedule), **scenario})],
            env=stepped, capture_output=True, text=True, timeout=55)
        assert done.returncode == 0, done.stderr[-2000:]
        dead = [f"{' '.join(c[2:])} exited with {p.returncode}:\n{log.read_text()[-600:]}"
                for c, p, log in zip(commands, procs, logs) if p.poll() is not None]
        assert not dead, "\n".join(dead)
    finally:
        for p in procs:
            p.kill()
        for p in procs:
            p.wait()
    seen = json.loads(done.stdout.strip().splitlines()[-1])
    start = seen["start"]  # monotonic
    seen["published"] = [
        (float(before) - start, float(after) - start, float(waited)) for before, after, waited
        in map(str.split, shim.with_name("published").read_text().splitlines())]
    return seen


def explain_gap(published, at, gap):
    """Where a gap in the zeros came from, from RECOVER's own log."""
    rows = [r for r in published if at - 0.1 <= r[0] <= at + gap + 0.1]
    if len(rows) < 2:
        return "RECOVER published nothing around it"
    pause, first, second = max((b[0] - a[0], a, b) for a, b in zip(rows, rows[1:]))
    call = max(after - before for before, after, _ in rows)
    return (f"RECOVER's longest pause between publishes was {pause:.2f} s, of which its thread "
            f"waited {second[2] - first[2]:.2f} s for a CPU; the longest publish call took "
            f"{call:.2f} s. If the pause is short, the gap was in transport or the observer")


BACK, FORWARD, BACK_AGAIN, DURATION = 2.0, 7.0, 9.0, 13.0


@pytest.fixture(scope="module")
def nodes_run(rmw, shim):
    names = ["TopicRateMonitor", "PoseDriftMonitor", "JsonStateParser", "DiagnosisNode"]
    commands = [[*SCENARIO, "node", n] for n in names]
    # A message that arrives just after a step wakes a frozen node and hides the
    # stall, so these two get no messages from the others. RECOVER holds from
    # its start; without hints, DIAGNOSE cannot release it either.
    commands.append([*SCENARIO, "node", "ContextBuffer",
                     "-r", "/helix/metrics:=/clock_step/unused_metrics"])
    commands.append([*SCENARIO, "node", "RecoveryNode",
                     "-r", "/helix/recovery_hints:=/clock_step/unused_hints"])
    return _run(rmw, shim, commands, ready=list(LIMITS), duration=DURATION, fault_at=BACK - 1,
                steps=[(BACK, -STEP), (FORWARD, STEP), (BACK_AGAIN, -2 * STEP)])


def test_recover_never_stops_publishing(nodes_run):
    """Publisher continuity. Says nothing about who receives the zeros."""
    published = [0.0, *(r[0] for r in nodes_run["published"] if 0 <= r[0] <= DURATION), DURATION]
    gap, at = max((b - a, a) for a, b in zip(published, published[1:]))
    assert gap <= PUBLISH_LIMIT, (
        f"no publish for {gap:.2f} s. {explain_gap(nodes_run['published'], at, gap)}")


@pytest.mark.parametrize("output", LIMITS)
def test_output_never_falls_silent(nodes_run, output):
    """Delivery to another process."""
    times = [0.0, *nodes_run.get(output, []), DURATION]
    gap, at = max((b - a, a) for a, b in zip(times, times[1:]))
    assert gap <= LIMITS[output], (
        f"{output} was silent for {gap:.2f} s from {at:.2f} s"
        + (f". {explain_gap(nodes_run['published'], at, gap)}" if output == "zero" else ""))


def test_hold_is_released_on_time(nodes_run):
    """One fault 1 s before the step back: RESUME is due 3 s after the fault."""
    assert len(nodes_run["STOP_AND_HOLD"]) == 1
    assert [t - BACK for t in nodes_run["RESUME"]] == [pytest.approx(2.0, abs=0.7)]


def test_stop_masked_by_twist_mux_raises_a_fault(rmw, shim):
    """twist_mux 4.3.0: after a step back, the idle joystick masks the stop."""
    teleop_end, back = 1.0, 4.0
    mux = os.path.join(get_package_prefix("twist_mux"), "lib", "twist_mux", "twist_mux")
    seen = _run(
        rmw, shim,
        [[mux, "--ros-args", "--params-file", str(MUX_YAML), "-r", "cmd_vel_out:=/cmd_vel"],
         [*SCENARIO, "node", "RecoveryNode", "-p", "mux_output_topic:=/cmd_vel"]],
        ready=["zero", "mux other"], teleop_until=teleop_end, steps=[(back, -STEP)], duration=7.0)
    settled, faults = teleop_end + 1.0, seen["fault helix_recovery_node"]
    assert [t for t in seen["mux zero"] if settled < t < back], "the stop never got through"
    assert not [t for t in faults if settled < t < back], "false alarm"
    if [t for t in seen["mux zero"] if t > back + 0.5]:
        pytest.fail("twist_mux no longer masks the stop: update docs/LIMITATIONS.md")
    late = [t - back for t in faults if t > back]
    assert late and late[0] <= 1.0, f"fault after {late} s"
