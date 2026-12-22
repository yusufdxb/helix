"""HELIX must keep working while the wall clock is stepped, under both RMWs.

Every node runs in its own process with the clock_step_shim.c wall clock, which
steps back, forward and back again. An observer with a steady clock measures
the longest silence of each output.

Two things stalled before. rclpy timers on the node clock did not fire until
the clock caught up. And CycloneDDS, the robot's RMW, waits with an absolute
wall-clock deadline, so a step back froze a node until its next message.
"""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest
from ament_index_python.packages import PackageNotFoundError, get_package_prefix

HERE = Path(__file__).resolve().parent
SCENARIO = [sys.executable, str(HERE / "clock_step_scenario.py")]
MUX_YAML = HERE.parent / "config" / "twist_mux.yaml"
RMWS = ["rmw_fastrtps_cpp", "rmw_cyclonedds_cpp"]
STEP = 30.0
STARTUP_SEC = 5.0

# Longest silence allowed. twist_mux drops an input after 0.5 s without a
# message, so a longer gap in the zeros would let nav drive during a stop.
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


def _run(rmw, shim, commands, steps, start, end, publisher, when):
    """Run commands under the stepped clock; return what the observer saw."""
    env = {**os.environ, "RMW_IMPLEMENTATION": rmw}
    env.pop("CYCLONEDDS_URI", None)
    stepped = {**env, "LD_PRELOAD": str(shim),
               "CLOCK_STEPS": ",".join(f"{at}:{offset}" for at, offset in steps)}
    procs = [
        subprocess.Popen(c, env=stepped, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        for c in commands]
    try:
        done = subprocess.run(
            [*SCENARIO, "observe", str(start), str(end), publisher, str(when)],
            env=env, capture_output=True, text=True, timeout=end - time.monotonic() + 15)
        assert done.returncode == 0, done.stderr[-2000:]
        assert [p.poll() for p in procs] == [None] * len(procs), "a node process died"
    finally:
        for p in procs:
            p.kill()
        for p in procs:
            p.wait()
    return json.loads(done.stdout.strip().splitlines()[-1])


@pytest.fixture(scope="module")
def nodes_run(rmw, shim):
    start = time.monotonic() + STARTUP_SEC
    back, forward, back_again, end = start + 2, start + 7, start + 9, start + 13
    names = ["TopicRateMonitor", "PoseDriftMonitor", "JsonStateParser",
             "ContextBuffer", "DiagnosisNode"]
    commands = [[*SCENARIO, "node", n] for n in names]
    # RECOVER holds from its start; its hint topic is moved so that DIAGNOSE
    # neither releases it nor wakes it with a message.
    commands.append([*SCENARIO, "node", "RecoveryNode",
                     "-r", "/helix/recovery_hints:=/clock_step/unused_hints"])
    seen = _run(rmw, shim, commands,
                [(back, -STEP), (forward, STEP), (back_again, -2 * STEP)],
                start, end, "fault", back - 1)
    return seen, start, back, end


@pytest.mark.parametrize("output", LIMITS)
def test_output_never_falls_silent(nodes_run, output):
    seen, start, _back, end = nodes_run
    times = [start, *seen.get(output, []), end]
    gap = max(b - a for a, b in zip(times, times[1:]))
    assert gap <= LIMITS[output], f"{output} was silent for {gap:.2f} s"


def test_hold_is_released_on_time(nodes_run):
    """One fault 1 s before the step back: RESUME is due 3 s after the fault."""
    seen, _start, back, _end = nodes_run
    assert len(seen["STOP_AND_HOLD"]) == 1
    assert [t - back for t in seen["RESUME"]] == [pytest.approx(2.0, abs=0.7)]


def test_stop_masked_by_twist_mux_raises_a_fault(rmw, shim):
    """twist_mux 4.3.0: after a step back, the idle joystick masks the stop."""
    start = time.monotonic() + STARTUP_SEC
    teleop_end, back, end = start + 1, start + 4, start + 7
    mux = os.path.join(get_package_prefix("twist_mux"), "lib", "twist_mux", "twist_mux")
    seen = _run(
        rmw, shim,
        [[mux, "--ros-args", "--params-file", str(MUX_YAML), "-r", "cmd_vel_out:=/cmd_vel"],
         [*SCENARIO, "node", "RecoveryNode", "-p", "mux_output_topic:=/cmd_vel"]],
        [(back, -STEP)], start, end, "teleop", teleop_end)
    settled, faults = teleop_end + 1.0, seen["fault helix_recovery_node"]
    assert [t for t in seen["mux zero"] if settled < t < back], "the stop never got through"
    assert not [t for t in faults if settled < t < back], "false alarm"
    if [t for t in seen["mux zero"] if t > back + 0.5]:
        pytest.fail("twist_mux no longer masks the stop: update docs/LIMITATIONS.md")
    late = [t - back for t in faults if t > back]
    assert late and late[0] <= 1.0, f"fault after {late} s"
