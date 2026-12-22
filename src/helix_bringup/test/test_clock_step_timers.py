"""HELIX timers must keep firing when the wall clock is stepped.

rclpy timers default to the node clock, which is the wall clock on a robot.
Step that back an hour and such a timer does not fire for an hour: metrics,
watchdog checks, heartbeats and the zero-velocity stop command all cease.
"""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent

# timer -> period in seconds
TIMERS = {
    "helix_topic_rate_monitor:_publish": 0.5,
    "helix_pose_drift_monitor:_publish": 0.5,
    "helix_json_state_parser:_publish": 0.5,
    "helix_heartbeat_monitor:_check_heartbeats": 0.5,
    "helix_heartbeat_monitor:_publish_health": 1.0,
    "helix_diagnosis_node:_on_tick": 0.1,
    "helix_diagnosis_node:_beat": 0.1,
    "helix_recovery_node:_on_publish_tick": 0.05,
    "helix_recovery_node:_beat": 0.1,
    "helix_recovery_node:_assert": 0.1,
    "zero_twist": 0.05,
}
PHASE_SEC = 2.5


@pytest.fixture(scope="module")
def phases(tmp_path_factory):
    shim = tmp_path_factory.mktemp("shim") / "clock_step_shim.so"
    subprocess.run(
        ["cc", "-shared", "-fPIC", "-o", str(shim), str(HERE / "clock_step_shim.c")],
        check=True)
    done = subprocess.run(
        [sys.executable, str(HERE / "clock_step_scenario.py")],
        env={**os.environ, "LD_PRELOAD": str(shim)},
        capture_output=True, text=True, timeout=50)
    assert done.returncode == 0, done.stderr[-2000:]
    return json.loads(done.stdout.strip().splitlines()[-1])


@pytest.mark.parametrize("phase", ["steady", "back", "forward", "back_again"])
@pytest.mark.parametrize("timer", TIMERS)
def test_timer_keeps_its_rate(phases, timer, phase):
    expected = PHASE_SEC / TIMERS[timer]
    count = phases[phase].get(timer, 0)
    # Wide enough for a loaded CI runner; a frozen timer reads 0 or 1.
    assert 0.5 * expected <= count <= 1.5 * expected + 2, phases[phase]
