"""What nodes conclude after they were frozen while messages queued up.

Every node runs as its real executable. All are stopped with SIGSTOP for 7 s
while their inputs continue, then resumed. The queued messages arrive all at
once and nothing tells their age, so for SETTLE_SEC the nodes must take them for
neither proof of life nor proof of a fault, and must never lose a stop.

Runs under the RMW in RMW_IMPLEMENTATION. CI runs it under both.
"""
import math
import os
import signal
import subprocess
import time
from collections import defaultdict

import pytest
import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.msg import TransitionEvent
from lifecycle_msgs.srv import ChangeState, GetState
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray, MultiArrayDimension, String

from helix_msgs.msg import FaultEvent, RecoveryAction, RecoveryHint

FREEZE = 7.0    # longer than every timeout, shorter than the 10 s DDS lease
AFTER = 12.0    # observed after the resume
BEFORE = 8.0    # inputs before the freeze
SETTLE_SEC = 3.5  # helix_core.timebase.SETTLE_SEC
pytestmark = pytest.mark.timeout(120)

# tag: (package, executable, parameters)
NODES = {
    "monitor": ("helix_core", "helix_heartbeat_monitor", []),
    "detector": ("helix_core", "helix_anomaly_detector", []),
    "detector_cpp": ("helix_sensing_cpp", "helix_anomaly_detector", []),
    "diagnosis": ("helix_diagnosis", "helix_diagnosis_node", []),
    "recovery_queue": ("helix_recovery", "helix_recovery_node", ["enabled:=true"]),
    "recovery_hold": ("helix_recovery", "helix_recovery_node", ["enabled:=true"]),
    "rates": ("helix_adapter", "helix_topic_rate_monitor",
              ["topics:=[/utlidar/imu,/utlidar/robot_odom]"]),
    "pose": ("helix_adapter", "helix_pose_drift_monitor", []),
}
# (start, goal) of a transition that fails: configuring -> unconfigured, and
# activating -> inactive.
REFUSALS = {(10, 1), (13, 2)}
DETECTORS = ["detector", "detector_cpp"]


def topic(tag, name):
    """Each node has private HELIX topics, so that only its own inputs reach it."""
    return f"/frozen/{tag}/{name}"


def _metric(label, value):
    msg = Float64MultiArray(data=[float(value)])
    msg.layout.dim = [MultiArrayDimension(label=label, size=1, stride=1)]
    return msg


def _pose(t):
    msg = PoseStamped()
    msg.pose.position.x = 0.5 * t
    return msg


def _hint(action):
    return RecoveryHint(suggested_action=action, rule_matched="R2" if action == "RESUME" else "R1")


LIDAR_FAULT = FaultEvent(
    node_name="rate_hz/utlidar_cloud", fault_type="ANOMALY", severity=2,
    context_keys=["metric_name"], context_values=["rate_hz/utlidar_cloud"])


def _inputs():
    """[(time, topic, message)], with 0 at the freeze and FREEZE at the resume."""
    end, out = FREEZE + AFTER, []

    def every(period, name, message, start=-BEFORE, stop=end):
        count = int(round((stop - start) / period))
        out.extend((start + i * period, name, message(start + i * period)) for i in range(count))

    # "dead" stops 1 s into the freeze: 6 s of silence when the monitor resumes.
    every(0.1, topic("monitor", "heartbeat"), lambda _: String(data="dead"), stop=1.0)
    every(0.1, topic("monitor", "heartbeat"), lambda _: String(data="alive"))
    every(0.05, "/utlidar/imu", lambda _: Imu(), stop=1.0)
    every(0.05, "/utlidar/robot_odom", lambda _: Odometry())
    every(0.05, "/utlidar/robot_pose", _pose, stop=1.0)

    def normal(t):
        return 10.0 + (round(t * 4) % 3) * 0.1

    for tag in DETECTORS:
        # Bad for 1 s, half the duration gate; and bad from 4 s before the resume.
        every(0.25, topic(tag, "metrics"), lambda t: _metric(
            "brief", math.nan if -0.25 <= t < 0.75 else normal(t)))
        every(0.25, topic(tag, "metrics"), lambda t: _metric(
            "lasting", math.nan if t >= FREEZE - 4.0 else normal(t)))
    out.append((-1.0, topic("diagnosis", "faults"), LIDAR_FAULT))
    out.append((-1.0, topic("recovery_hold", "recovery_hints"), _hint("STOP_AND_HOLD")))
    out.append((3.0, topic("recovery_hold", "recovery_hints"), _hint("RESUME")))
    # 5.8 s between the stops, more than the 5 s cooldown.
    for t, action in ((0.5, "STOP_AND_HOLD"), (4.0, "RESUME"), (6.3, "STOP_AND_HOLD")):
        out.append((t, topic("recovery_queue", "recovery_hints"), _hint(action)))
    return sorted(out, key=lambda item: item[0])


OUTPUTS = {
    "faults": FaultEvent, "recovery_hints": RecoveryHint, "recovery_actions": RecoveryAction,
    "metrics": Float64MultiArray, "cmd_vel": Twist, "node_health": DiagnosticArray}
OBSERVED = {
    "monitor": ["faults", "node_health"], "detector": ["faults"], "detector_cpp": ["faults"],
    "diagnosis": ["recovery_hints"], "recovery_queue": ["recovery_actions", "cmd_vel", "faults"],
    "recovery_hold": ["recovery_actions", "cmd_vel", "faults"], "rates": ["metrics", "faults"],
    "pose": ["metrics", "faults"]}


@pytest.fixture(scope="module")
def seen(tmp_path_factory):
    """(tag, output) -> [(seconds after the resume, message)]."""
    return _run(tmp_path_factory.mktemp("frozen"))


def _run(logs):
    context = Context()
    rclpy.init(context=context)
    observer = rclpy.create_node("frozen_observer", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(observer)
    records = defaultdict(list)
    procs, clients, files, went_back = {}, {}, {}, []

    def spin_until(end, done=lambda: False):
        while time.monotonic() < end and not done():
            executor.spin_once(timeout_sec=0.005)
        return done()

    try:
        for tag, (package, executable, params) in NODES.items():
            remaps = [f"__node:={tag}"] + [
                f"/helix/{n}:={topic(tag, n)}" for n in (*OUTPUTS, "heartbeat")]
            files[tag] = (logs / tag).open("w")
            procs[tag] = subprocess.Popen(
                ["setpriv", "--pdeathsig", "KILL",
                 os.path.join(get_package_prefix(package), "lib", package, executable), "--ros-args",
                 *(a for r in remaps for a in ("-r", r)), *(a for p in params for a in ("-p", p))],
                stdout=files[tag], stderr=subprocess.STDOUT)
            clients[tag] = (observer.create_client(ChangeState, f"/{tag}/change_state"),
                            observer.create_client(GetState, f"/{tag}/get_state"))
            observer.create_subscription(
                TransitionEvent, f"/{tag}/transition_event",
                lambda m, tag=tag: went_back.append(tag)
                if (m.start_state.id, m.goal_state.id) in REFUSALS else None, 10)
            for name in OBSERVED[tag]:
                observer.create_subscription(
                    OUTPUTS[name], topic(tag, name),
                    lambda m, key=(tag, name): records[key].append((time.monotonic(), m)), 200)
        def call(client, request):
            """The response, or None if it got lost before discovery was complete."""
            assert spin_until(time.monotonic() + 40, client.service_is_ready), client.srv_name
            future = client.call_async(request)
            return future.result() if spin_until(time.monotonic() + 3, future.done) else None

        # configure -> inactive (2), activate -> active (3); the state decides.
        for transition, goal in ((1, 2), (3, 3)):
            for tag, (change, get) in clients.items():
                request = ChangeState.Request()
                request.transition.id = transition
                for _attempt in range(5):
                    state = call(get, GetState.Request())
                    if state is not None and state.current_state.id == goal:
                        break
                    if state is not None:
                        answer = call(change, request)
                        # Only a lost answer is asked for again, not a refusal. A
                        # refusal whose answer was lost still shows as an event.
                        assert answer is None or answer.success, f"{tag} refused {transition}"
                        spin_until(time.monotonic() + (0.5 if answer is None else 0.0))
                        assert tag not in went_back, f"{tag} refused {transition}"
                else:
                    pytest.fail(f"{tag} did not reach state {goal}")
        inputs = _inputs()
        pubs = {name: observer.create_publisher(
            type(m), name, 200 if name.startswith("/frozen") else 10) for _, name, m in inputs}
        assert spin_until(time.monotonic() + 30, lambda: all(
            p.get_subscription_count() >= 1 for p in pubs.values()))
        spin_until(time.monotonic() + 1.0)

        zero = time.monotonic() + BEFORE + 0.1
        events = [(t, lambda n=name, m=m: pubs[n].publish(m)) for t, name, m in inputs]
        # A short second freeze must not make them forget the long one.
        for at, sig in ((0.0, signal.SIGSTOP), (FREEZE, signal.SIGCONT),
                        (FREEZE + 0.3, signal.SIGSTOP), (FREEZE + 0.7, signal.SIGCONT)):
            events.append((at, lambda s=sig: [p.send_signal(s) for p in procs.values()]))
        for at, action in sorted(events, key=lambda e: e[0]):
            spin_until(zero + at)
            action()
        spin_until(zero + FREEZE + AFTER)
        assert {t: p.poll() for t, p in procs.items() if p.poll() is not None} == {}
    finally:
        for p in procs.values():
            p.kill()
            p.wait()
        for f in files.values():
            f.close()
        executor.remove_node(observer)
        observer.destroy_node()
        rclpy.shutdown(context=context)
    return {k: [(t - zero - FREEZE, m) for t, m in v] for k, v in records.items()}


def _after(seen, tag, name):
    return [(round(t, 2), m) for t, m in seen.get((tag, name), []) if t >= 0.0]


def _faults(seen, tag, kind):
    return [(t, m) for t, m in _after(seen, tag, "faults")
            if m.fault_type == kind or kind in m.context_values]


def _cyclone():
    return rclpy.get_rmw_implementation_identifier() == "rmw_cyclonedds_cpp"


def test_dead_node_is_not_reported_healthy(seen):
    levels = [(t, st.level) for t, m in _after(seen, "monitor", "node_health")
              for st in m.status if st.name == "dead"]
    assert levels
    assert [x for x in levels if x[1] == b"\x00"] == []
    crashes = [t for t, m in _faults(seen, "monitor", "CRASH") if m.node_name == "dead"]
    assert crashes, "a dead node must still be reported"


def test_living_node_is_not_reported_crashed(seen):
    assert [t for t, m in _faults(seen, "monitor", "CRASH") if m.node_name == "alive"] == []


@pytest.mark.parametrize("tag", DETECTORS)
def test_brief_anomaly_does_not_grow_with_the_freeze(seen, tag):
    assert [t for t, m in _faults(seen, tag, "ANOMALY") if m.node_name == "brief"] == []


@pytest.mark.parametrize("tag", DETECTORS)
def test_lasting_anomaly_is_reported(seen, tag):
    times = [t for t, m in _faults(seen, tag, "ANOMALY") if m.node_name == "lasting"]
    # The 2 s gate starts at the resume, and again after the second freeze or
    # when FastDDS redelivers late.
    assert times and times[0] <= (3.0 if _cyclone() else 6.0), times


def test_frozen_time_does_not_count_as_clear(seen):
    """DIAGNOSE saw no fault because it was frozen, not because it was over."""
    resumes = [t for t, m in _after(seen, "diagnosis", "recovery_hints")
               if m.suggested_action == "RESUME"]
    assert resumes and resumes[0] >= 2.9


def test_last_queued_stop_is_in_effect(seen):
    """STOP, RESUME, STOP over 5.8 s, handled at once: the robot must be held."""
    actions = [(m.action, m.status) for _, m in _after(seen, "recovery_queue", "recovery_actions")]
    assert actions == [
        ("STOP_AND_HOLD", "ACCEPTED"), ("RESUME", "DEFERRED_AFTER_PAUSE"),
        ("STOP_AND_HOLD", "ACCEPTED")]
    zeros = [t for t, _ in _after(seen, "recovery_queue", "cmd_vel")]
    assert zeros and zeros[-1] > AFTER - 0.5


def test_queued_resume_still_releases_in_the_end(seen):
    """DIAGNOSE sends RESUME once, so RECOVER must not drop it."""
    actions = _after(seen, "recovery_hold", "recovery_actions")
    assert [m.status for _, m in actions] == ["DEFERRED_AFTER_PAUSE", "ACCEPTED"]
    released = actions[-1][0]
    assert released >= SETTLE_SEC
    zeros = [t for t, _ in _after(seen, "recovery_hold", "cmd_vel")]
    assert zeros and abs(zeros[-1] - released) < 0.5


def test_recovery_reports_the_lapse_in_the_stop(seen):
    lapses = _faults(seen, "recovery_hold", "stop_not_published")
    assert lapses and lapses[0][0] <= 0.5


def _metrics(seen, tag, label):
    return [(t, m.data[0]) for t, m in _after(seen, tag, "metrics")
            if m.layout.dim[0].label == label]


def test_dead_source_gets_no_value(seen):
    """Unknown first, then stale (NaN): never a number."""
    for tag, label in (("rates", "rate_hz/utlidar_imu"), ("pose", "pose/displacement_rate_m_s")):
        values = _metrics(seen, tag, label)
        assert values and all(math.isnan(v) for _, v in values), (label, values)


def test_living_source_is_unknown_and_then_right(seen):
    values = _metrics(seen, "rates", "rate_hz/utlidar_robot_odom")
    assert values and all(18.0 <= v <= 22.0 for _, v in values), values
    assert values[0][0] >= SETTLE_SEC + 5.0


@pytest.mark.parametrize("tag", ["monitor", *DETECTORS, "recovery_hold", "rates", "pose"])
def test_node_says_that_it_did_not_run(seen, tag):
    reports = _faults(seen, tag, "not_running")
    assert 1 <= len(reports) <= 2   # the second freeze exceeds only the shortest timeout
    assert float(reports[0][1].context_values[1]) == pytest.approx(FREEZE, abs=0.5)
