"""The observe-only GO2 monitor as a real process, fed with synthetic Unitree messages.

Needs helix_monitor_node, so unitree_go and unitree_api in the workspace.
"""

import os
import signal
import time

import pytest
from conftest import exe
from helix_msgs.msg import FaultEvent, StopVerdict
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data

unitree_api = pytest.importorskip("unitree_api.msg")
unitree_go = pytest.importorskip("unitree_go.msg")
from sensor_msgs.msg import Imu  # noqa: E402

STOP_MOVE, DAMP, MOVE = 1003, 1001, 1008
# One raw group is enough here; the shipped thresholds are tested on recordings by the v2 study.
CFG = """rate lidar_imu min_hz=20 max_hz=400 timeout_s=0.5
group joints low ch=6,7,8 raw=1 quiet=0.2 moving=1.0
stop window_s=0.5 deadline_s=2 stale_s=0.3 min_groups=1 require_raw=1
"""


class Mon:
    def __init__(self, g, cfg=CFG, env=None, **params):
        self.g = g
        (g.tmp / "m.cfg").write_text(cfg)
        self.faults = g.watch("/helix/faults", FaultEvent, 50, get=lambda m: (m.fault_type, m.context_values[0], m.severity))
        self.verdicts = g.watch("/helix/stop_verdict", StopVerdict, 10, lambda m: m.verdict)
        self.req = g.node.create_publisher(unitree_api.Request, "/api/sport/request", 10)
        self.low = g.node.create_publisher(unitree_go.LowState, "/lowstate", qos_profile_sensor_data)
        self.imu = g.node.create_publisher(Imu, "/utlidar/imu", qos_profile_sensor_data)
        self.dq, self.n, self.feeding = 0.0, 0, True
        g.node.create_timer(0.01, self.feed)
        self.args, self.env = params, env
        self.proc = self.start()

    def start(self):
        a = [exe("helix_monitor", "helix_monitor_node"), "--ros-args", "-p", f"config:={self.g.tmp}/m.cfg"]
        for k, v in self.args.items():
            a += ["-p", f"{k}:={v}"]
        return self.g.run(a, "monitor", self.env)

    def feed(self):
        if not self.feeding:
            return
        self.n += 1
        m = unitree_go.LowState()
        m.tick = self.n
        for i in range(12):
            m.motor_state[i].dq = self.dq * (1 if self.n % 2 else -1)
        self.low.publish(m)
        i = Imu()
        i.header.stamp.sec = self.n
        self.imu.publish(i)

    def request(self, api):
        r = unitree_api.Request()
        r.header.identity.api_id = api
        self.req.publish(r)

    def ready(self):
        self.g.until(lambda: self.req.get_subscription_count() and self.low.get_subscription_count()
                     and self.imu.get_subscription_count() and self.g.node.count_publishers("/helix/faults"), 30, "monitor")
        # The first message was seen and the evidence window is full; a starved feed may raise RATE meanwhile.
        self.g.spin(1.5)
        self.g.until(lambda: not self.rate_raised(), 60, "a steady feed")

    def rate_raised(self):
        return [f[2] for _, f in self.faults if f[:2] == ("RATE", "lidar_imu")][-1:] == [2]


def test_publishes_only_faults_and_verdicts(graph):
    Mon(graph).ready()
    got = {t for t, _ in graph.node.get_publisher_names_and_types_by_node("helix_monitor", "/")}
    assert got - {"/rosout", "/parameter_events"} == {"/helix/faults", "/helix/stop_verdict"}


def test_only_stopmove_counts_as_a_stop(graph):
    m = Mon(graph)
    m.ready()
    for api in (DAMP, MOVE):
        m.request(api)
    graph.spin(3)
    assert m.verdicts == []
    m.request(STOP_MOVE)
    graph.until(lambda: m.verdicts, 15, "verdict")
    assert len(m.verdicts) == 1 and m.verdicts[0][1] in ("VERIFIED", "UNVERIFIED")  # UNVERIFIED: starved feed


def test_repeated_stopmove_on_a_moving_robot_is_failed(graph):
    """Before: every repeat restarted the deadline, so a robot that ignored the stop got no verdict."""
    m = Mon(graph)
    m.dq = 3.0
    m.ready()
    graph.node.create_timer(0.1, lambda: m.request(STOP_MOVE))
    t = time.monotonic()
    graph.until(lambda: m.verdicts, 15, "verdict during a repeated stop")
    assert m.verdicts[0][1] in ("FAILED", "UNVERIFIED")  # UNVERIFIED: starved feed. The unit test pins FAILED.
    assert m.verdicts[0][0] - t < 10


def test_monitor_restarted_during_a_fault_reports_it(graph):
    """Before: a sensor that was already dead when the monitor (re)started was never reported on a topic."""
    graph.without_shared_memory()
    m = Mon(graph)
    m.ready()
    m.feeding = False
    graph.until(m.rate_raised, 15, "rate fault")
    m.proc.kill()
    m.start()
    t = time.monotonic()
    graph.until(lambda: any(s > t and f == ("SILENT", "lidar_imu", 2) for s, f in m.faults), 40, "fault after restart")
    m.feeding = True
    graph.until(lambda: any(s > t and f == ("SILENT", "lidar_imu", 0) for s, f in m.faults), 20, "clear")


def test_wall_clock_step_back_does_not_mute_the_monitor(graph, wall_clock):
    m = Mon(graph, env=wall_clock.env)
    m.ready()
    # The feed ends just before the step: a message after it would wake the node and hide the bug.
    m.feeding = False
    graph.spin(0.1)
    wall_clock.step(-300)
    graph.until(m.rate_raised, 15, "rate fault")


@pytest.mark.parametrize("cfg,params", [
    (CFG.replace("timeout_s=0.5", "timeout_s=inf"), {}), (CFG.replace("moving=1.0", "moving=nan"), {}),
    (CFG.replace("min_groups=1 require_raw=1", "min_groups=0 require_raw=0"), {}), (CFG, {"tick_hz": "0.0"}),
    (CFG, {"tick_hz": ".nan"}), (CFG, {"tick_hz": ".inf"})])
def test_invalid_configuration_refuses_to_start(graph, cfg, params):
    m = Mon(graph, cfg, **params)
    graph.until(lambda: m.proc.poll() is not None, 20, "refusal")
    assert m.proc.returncode == 1
    assert "helix_monitor:" in m.proc.log.read_text()


def test_runtime_parameter_change_is_refused(graph):
    m = Mon(graph)
    cli = graph.node.create_client(SetParametersAtomically, "/helix_monitor/set_parameters_atomically")
    graph.until(cli.service_is_ready, 30, "parameter service")
    f = cli.call_async(SetParametersAtomically.Request(parameters=[Parameter("tick_hz", value=1.0).to_parameter_msg()]))
    graph.until(f.done, 15, "reply")
    assert not f.result().result.successful
    m.proc.send_signal(signal.SIGINT)
    m.proc.wait(15)


RANGE = CFG + "range low ch=6 lo=-1 hi=1 hold_s=0 clear_s=1.5\n"


def test_a_freeze_does_not_clear_a_fault(graph):
    """The value is good for a moment, then the monitor is frozen past clear_s and the source dies.
    Before: one queued sample after the resume cleared the fault."""
    m = Mon(graph, RANGE)
    m.ready()

    def state():
        return [f[2] for _, f in m.faults if f[0] == "RANGE"][-1:]

    m.dq = 3.0
    graph.until(lambda: state() == [2], 15, "the range fault")
    m.dq = 0.0
    graph.spin(0.3)  # good, but for less than clear_s
    os.kill(m.proc.pid, signal.SIGSTOP)
    graph.spin(1)
    m.feeding = False
    graph.spin(2)
    os.kill(m.proc.pid, signal.SIGCONT)
    graph.spin(3)
    assert state() == [2]
    m.feeding = True
    graph.until(lambda: state() == [0], 15, "the clear on fresh samples")


def test_a_freeze_does_not_verify_a_stop(graph):
    """The robot is quiet when the monitor freezes with a stop pending, and the source dies."""
    m = Mon(graph)
    m.ready()
    m.request(STOP_MOVE)
    graph.spin(0.1)
    os.kill(m.proc.pid, signal.SIGSTOP)
    graph.spin(0.2)
    m.feeding = False
    graph.spin(0.25)
    os.kill(m.proc.pid, signal.SIGCONT)
    graph.until(lambda: m.verdicts, 10, "verdict")
    assert m.verdicts[0][1] == "UNVERIFIED"


def test_a_queued_sample_does_not_clear_silence(graph):
    """The source comes up and dies again while the monitor is frozen. Only the queue has its samples."""
    m = Mon(graph)
    m.feeding = False

    def state():
        return [f[2] for _, f in m.faults if f[:2] == ("SILENT", "lidar_imu")][-1:]

    graph.until(lambda: state() == [2], 30, "the silence alarm")
    os.kill(m.proc.pid, signal.SIGSTOP)
    m.feeding = True
    graph.spin(1)
    m.feeding = False
    graph.spin(1)
    os.kill(m.proc.pid, signal.SIGCONT)
    graph.spin(3)
    assert state() == [2]
    m.feeding = True
    graph.until(lambda: state() == [0], 15, "the clear on fresh samples")


def test_short_stalls_with_a_source_on_another_clock_raise_nothing(graph, wall_clock):
    """The robot's clock is 5 s off, as on a computer without NTP. Before: each 0.2 s stall made the monitor
    ignore the samples for 1 s and report the feed as dead."""
    wall_clock.step(5)
    m = Mon(graph, env=wall_clock.env)
    m.ready()
    n = len(m.faults)
    for _ in range(5):
        os.kill(m.proc.pid, signal.SIGSTOP)
        graph.spin(0.2)
        os.kill(m.proc.pid, signal.SIGCONT)
        graph.spin(1.3)
    assert [f for _, f in m.faults[n:] if f[0] == "RATE" and f[2] == 2] == []
    m.feeding = False
    graph.until(m.rate_raised, 10, "the real loss")


def test_a_monitor_that_keeps_freezing_says_so(graph):
    m = Mon(graph)
    m.ready()
    for _ in range(4):
        os.kill(m.proc.pid, signal.SIGSTOP)
        graph.spin(0.7)
        os.kill(m.proc.pid, signal.SIGCONT)
        graph.spin(0.5)

    def state():
        return [f[2] for _, f in m.faults if f[0] == "NOT_RUNNING"]

    graph.until(state, 10, "the blind report")
    graph.until(lambda: state()[-1] == 0, 10, "its clear")
    assert not m.rate_raised()
