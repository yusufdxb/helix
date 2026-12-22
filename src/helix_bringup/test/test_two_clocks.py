"""Sensors on other computers, stalls and clock steps must not stop the robot.

The real rate monitor, both detectors and DIAGNOSE run as a chain. The sources
are processes whose wall clocks are 100 s behind and 100 s ahead. HELIX stalls
every 3 s, its clock is stepped, and it is frozen with a step during the freeze.
While the sources are healthy no STOP hint may appear. Then one source dies, the
stalls go on, and a STOP hint must appear.

Runs under the RMW in RMW_IMPLEMENTATION. CI runs it under both. The clock
steps are emulated by clock_step_shim.c.
"""
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_prefix

HERE = Path(__file__).resolve().parent
TIED = ["setpriv", "--pdeathsig", "KILL"]
pytestmark = pytest.mark.timeout(150)

STALL_SEC, STALL_EVERY = 0.3, 3.0
FREEZE_AT, FREEZE_SEC = 18.0, 4.0
DEATH = 33.0
END = 60.0
CYCLONE = os.environ.get("RMW_IMPLEMENTATION") == "rmw_cyclonedds_cpp"
# (time, HELIX's wall clock offset): during a stall, in the freeze, after it.
# After a step back of 3 s or more, processes under CycloneDDS can lose each other
# for seconds, with or without HELIX (scripts/cyclonedds_step_repro.py). HELIX is
# right to call a source stale then, so CycloneDDS gets a step back of 2 s here.
STEPS = [(3.1, 30.0), (20.0, 28.0 if CYCLONE else -30.0), (24.0, 30.0 if CYCLONE else 2.0)]
# Readings of each source before the scenario starts. Before the sources are
# connected the rate monitor calls them stale, and the detectors have no baseline.
WARM_UP_READINGS = 12
SOURCES = {"/utlidar/imu": -100.0, "/utlidar/robot_odom": 100.0}


def _source(topic):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    rclpy.init()
    kind, qos = (Imu, qos_profile_sensor_data) if topic.endswith("imu") else (Odometry, 10)
    pub = rclpy.create_node("source").create_publisher(kind, topic, qos)
    due = time.monotonic()
    while True:
        pub.publish(kind())
        due += 0.02
        time.sleep(max(0.0, due - time.monotonic()))


def _observe():
    """Print every hint, fault and rate with its monotonic arrival time."""
    import rclpy
    from std_msgs.msg import Float64MultiArray

    from helix_msgs.msg import FaultEvent, RecoveryHint
    rclpy.init()
    node = rclpy.create_node("two_clocks_observer")
    node.create_subscription(RecoveryHint, "/helix/recovery_hints", lambda m: print(
        json.dumps([time.monotonic(), m.suggested_action, m.fault_id]), flush=True), 100)
    node.create_subscription(Float64MultiArray, "/helix/metrics", lambda m: print(
        json.dumps([time.monotonic(), m.layout.dim[0].label, str(m.data[0])]), flush=True), 100)
    # The stamp tells a late delivery from a late fault: this clock is not stepped,
    # HELIX's is, so compare stamps with each other only.
    node.create_subscription(FaultEvent, "/helix/faults", lambda m: print(
        json.dumps([time.monotonic(), "fault", f"{m.node_name} {m.context_values[1]} "
                    f"stamped {m.timestamp:.2f}"]), flush=True), 100)
    rclpy.spin(node)


def _activate(names):
    """Configure and activate nodes by their state."""
    import rclpy
    from lifecycle_msgs.msg import TransitionEvent
    from lifecycle_msgs.srv import ChangeState, GetState
    rclpy.init()
    node = rclpy.create_node("two_clocks_activator")
    went_back = []  # configuring -> unconfigured, activating -> inactive: a refusal

    def call(kind, name, request):
        """The response, or None if it got lost before discovery was complete."""
        client = node.create_client(kind, name)
        assert client.wait_for_service(timeout_sec=30.0), f"{name} is not there"
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
        return future.result() if future.done() else None

    for name in names:
        node.create_subscription(
            TransitionEvent, f"/{name}/transition_event", lambda m, name=name: went_back.append(name)
            if (m.start_state.id, m.goal_state.id) in ((10, 1), (13, 2)) else None, 10)
    for name in names:
        for transition, goal in ((1, 2), (3, 3)):  # configure -> inactive, activate -> active
            request = ChangeState.Request()
            request.transition.id = transition
            for _attempt in range(5):
                state = call(GetState, f"/{name}/get_state", GetState.Request())
                if state is not None and state.current_state.id == goal:
                    break
                if state is not None:
                    answer = call(ChangeState, f"/{name}/change_state", request)
                    # Only a lost answer is asked for again, not a refusal. A
                    # refusal whose answer was lost still shows as an event.
                    assert answer is None or answer.success, f"{name} refused {transition}"
                    if answer is None:
                        rclpy.spin_once(node, timeout_sec=0.5)
                    assert name not in went_back, f"{name} refused {transition}"
            else:
                raise RuntimeError(f"{name} did not reach state {goal}")


@pytest.fixture(scope="module")
def events(tmp_path_factory):
    """[(seconds, kind, detail)]; 0 is when every node was active and had real rates."""
    sys.path.insert(0, str(HERE))
    from clock_step_scenario import write_schedule
    tmp = tmp_path_factory.mktemp("two_clocks")
    shim = tmp / "shim.so"
    subprocess.run(["cc", "-shared", "-fPIC", "-o", str(shim),
                    str(HERE / "clock_step_shim.c"), "-ldl"], check=True)
    procs, log = [], (tmp / "events").open("w")

    def start(command, steps=(), out=subprocess.DEVNULL):
        schedule = tmp / f"schedule{len(procs)}"
        schedule.write_bytes(bytes(4096))
        if steps:
            write_schedule(schedule, steps)
        procs.append(subprocess.Popen(
            [*TIED, *command], stdout=out, stderr=subprocess.DEVNULL,
            env={**os.environ, "LD_PRELOAD": str(shim), "CLOCK_STEPS_FILE": str(schedule)}))
        return procs[-1]

    def node(package, executable, name, *params):
        path = os.path.join(get_package_prefix(package), "lib", package, executable)
        return [path, "--ros-args", "-r", f"__node:={name}",
                *(a for p in params for a in ("-p", p))]

    def activate(*names):
        subprocess.run([sys.executable, __file__, "activate", *names], check=True, timeout=60)

    try:
        helix = {name: start(command) for name, command in {
            "rates": node("helix_adapter", "helix_topic_rate_monitor", "rates",
                          "topics:=[/utlidar/imu,/utlidar/robot_odom]"),
            "detector": node("helix_core", "helix_anomaly_detector", "detector",
                             "zscore_threshold:=4.0"),
            "detector_cpp": node("helix_sensing_cpp", "helix_anomaly_detector", "detector_cpp",
                                 "zscore_threshold:=4.0"),
            "diagnosis": node("helix_diagnosis", "helix_diagnosis_node", "diagnosis"),
        }.items()}
        start([sys.executable, __file__, "observe"], out=log)
        activate("detector", "detector_cpp", "diagnosis")
        # The rate monitor calls an absent topic stale, so it comes after the sources.
        sources = {t: start([sys.executable, __file__, "source", t], [(0.0, offset)])
                   for t, offset in SOURCES.items()}
        activate("rates")
        _wait_for_rates(tmp / "events")
        zero = time.monotonic()
        for i in range(len(helix)):
            write_schedule(tmp / f"schedule{i}", [(zero + at, off) for at, off in STEPS])

        actions = [(at, signal.SIGSTOP, STALL_SEC) for at in _stalls()]
        actions.append((FREEZE_AT, signal.SIGSTOP, FREEZE_SEC))
        todo = sorted([(at, helix.values(), sig) for at, sig, _ in actions] + [
            (at + length, helix.values(), signal.SIGCONT) for at, _, length in actions] + [
            (DEATH, [sources["/utlidar/imu"]], signal.SIGKILL)], key=lambda a: a[0])
        for at, targets, sig in todo:
            time.sleep(max(0.0, zero + at - time.monotonic()))
            for p in targets:
                p.send_signal(sig)
        time.sleep(max(0.0, zero + END - time.monotonic()))
        assert all(p.poll() is None for p in helix.values()), "a HELIX node died"
    finally:
        for p in procs:
            p.kill()
            p.wait()
        log.close()
    seen = [(round(t - zero, 2), kind, detail) for t, kind, detail in (
        json.loads(line) for line in (tmp / "events").read_text().splitlines())]
    for event in seen:   # shown by pytest if a test fails
        print(*event)
    return seen


def _wait_for_rates(events):
    deadline = time.monotonic() + 40.0
    while time.monotonic() < deadline:
        rows = [json.loads(line) for line in events.read_text().splitlines(keepends=True)
                if line.endswith("\n")]
        finite = [kind for _, kind, value in rows if kind.startswith("rate_hz/") and value != "nan"]
        if all(finite.count("rate_hz/" + topic[1:].replace("/", "_")) >= WARM_UP_READINGS
               for topic in SOURCES):
            return
        time.sleep(0.2)
    pytest.fail("the rate monitor never saw both sources")


def _stalls():
    at = STALL_EVERY
    while at < END - 1.0:
        if not FREEZE_AT - 1.0 < at < FREEZE_AT + FREEZE_SEC + 1.0:
            yield at
        at += STALL_EVERY


def test_healthy_sources_cause_no_stop(events):
    assert [e for e in events if e[1] == "STOP_AND_HOLD" and 0.0 <= e[0] < DEATH] == []


def test_a_dying_source_causes_a_stop_despite_the_stalls(events):
    stops = [e for e in events if e[1] == "STOP_AND_HOLD" and e[0] >= DEATH]
    # 5 s window, 2 s gate, and what the stalls cost. Under FastDDS a stall also
    # delays the metrics themselves; it took 15 s before stalls were handled too.
    assert stops and stops[0][0] <= DEATH + (12.0 if CYCLONE else 25.0), stops
    assert stops[0][2] == "rate_hz/utlidar_imu"


if __name__ == "__main__":
    if sys.argv[1] == "source":
        _source(sys.argv[2])
    elif sys.argv[1] == "activate":
        _activate(sys.argv[2:])
    else:
        _observe()
