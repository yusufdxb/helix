"""Command ownership, stop propagation, invalid parameters and clock steps, against the real healer.

Method and results: docs/v3/command_safety.md. Run with
    python3 -m pytest -q tests/graph/test_healer_graph.py
in a sourced workspace that holds helix_healer, helix_demo and twist_mux.
"""

import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
from conftest import HERE, LATCHED, exe
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rcl_interfaces.srv import SetParametersAtomically
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile
from rclpy.utilities import get_rmw_implementation_identifier
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool, String

ROOT = HERE.parents[1]
CYCLONE = get_rmw_implementation_identifier() == "rmw_cyclonedds_cpp"
MUX_YAML = ROOT / "src/helix_healer/config/twist_mux.yaml"
FAST = "healer startup_grace_s=5 verify_s=5\n"  # a loaded machine needs over 2 s to start and discover a node


def demo(name, topic, hz=20, extra="", keys="", tag=""):
    return (f"node {name} {keys}\nout {name} {topic} {hz}\n"
            f"exec {name} @helix_demo/demo_node --ros-args -p rate_hz:={float(hz)} -p outputs:=[{topic}] -p tag:={tag} {extra}\n")


def watch_modes(g):
    return g.watch("/helix/mode", String), g.watch("/helix/stop", Bool)


def texts(modes):
    return [m for _, m in modes]


def pid_of(g, name):
    """Pid of the managed node's current process, from the event log."""
    return int([e for e in g.events() if e["node"] == name and e["kind"] == "spawn"][-1]["detail"].split()[1])


# ---------------------------------------------------------------- who publishes what

def published_by(g, node):
    def get():
        try:
            return {t for t, _ in g.node.get_publisher_names_and_types_by_node(node, "/")}
        except Exception:  # not discovered yet
            return set()
    g.until(lambda: "/diagnostics" in get(), 30, f"{node} in the graph")
    g.spin(1.0)
    return get()


INFRA = {"/rosout", "/parameter_events"}


def test_acting_healer_publishes_no_command_topic(graph):
    graph.healer(FAST + demo("ctl", "/cmd_vel", tag=graph.tmp))
    assert published_by(graph, "helix_healer") - INFRA == {"/helix/mode", "/helix/stop", "/helix/heal_events", "/diagnostics"}


@pytest.mark.parametrize("how", ["parameter", "every node act=0"])
def test_observing_healer_has_no_stop_topic_and_does_nothing(graph, how):
    modes = graph.watch("/helix/mode", String)
    node = graph.run([exe("helix_demo", "demo_node"), "--ros-args", "-r", "__node:=ctl", "-p", "rate_hz:=20.0",
                      "-p", "outputs:=[/cmd_vel]", "-p", f"tag:={graph.tmp}"], "ctl")
    act = "act=0 " if how != "parameter" else ""
    graph.healer(FAST + f"node ctl {act}attach=tag:={graph.tmp}\nout ctl /cmd_vel 20\n",
                 observe_only="true" if how == "parameter" else "false")
    assert published_by(graph, "helix_healer") - INFRA == {"/helix/mode", "/helix/heal_events", "/diagnostics"}
    graph.until(lambda: graph.kinds("attach"), 30, "attach")
    graph.spin(3)
    node.kill()
    graph.until(lambda: graph.kinds("observe"), 30, "observe event")
    graph.spin(3)
    assert not graph.kinds("act", "given_up", "spawn", "fallback")
    assert texts(modes) == ["OBSERVE"]


def test_no_source_sends_damp():
    """Damp (api 1001) drops the GO2. StopMove (1003) is the only sport api id in the code, and nothing sends either."""
    for f in (ROOT / "src").rglob("*"):
        if f.suffix not in {".cpp", ".hpp", ".py", ".yaml", ".spec", ".cfg"} or "third_party" in f.parts or "test" in f.parts:
            continue
        if "helix_gate" in f.parts:  # sends velocity and StopMove by design; test_gate_graph.py checks what it sends
            continue
        text = f.read_text()
        assert not re.search(r"\b1001\b|\bdamp\b", text, re.I), f
        for typ in re.findall(r"create_(?:generic_)?publisher\s*<([^>]*)>", text):
            assert not re.search(r"Twist|Request|Sport|LowCmd", typ), (f, typ)


# ---------------------------------------------------------------- parameters

@pytest.mark.parametrize("line", ["healer verify_s=nan", "healer confirm_s=inf", "healer window_s=inf", "healer max_attempts=nan",
                                  "healer window_s=1", "healer tick_hz=nan"])
def test_invalid_spec_refuses_to_start(graph, line):
    p = graph.healer(line + "\n" + demo("ctl", "/x", tag=graph.tmp))
    graph.until(lambda: p.poll() is not None, 20, "refusal")
    assert p.returncode == 1
    assert "helix_healer: spec" in p.log.read_text()


@pytest.mark.parametrize("name,value", [("agent_lkg_hold_s", ".inf"), ("agent_dtx_ratio", ".nan"), ("agent_dtx_ratio", ".inf"),
                                        ("agent_gen_probation_s", ".inf"), ("agent_dtx_min_samples", "5000000000")])
def test_invalid_ros_parameter_refuses_to_start(graph, name, value):
    p = graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp), policy="agent", **{name: value})
    graph.until(lambda: p.poll() is not None, 20, "refusal")
    assert p.returncode == 1
    assert name in p.log.read_text()


def test_runtime_parameter_change_is_refused_not_ignored(graph):
    graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp))
    cli = graph.node.create_client(SetParametersAtomically, "/helix_healer/set_parameters_atomically")
    graph.until(cli.service_is_ready, 30, "parameter service")
    for name, value in (("observe_only", True), ("policy", "none"), ("agent_dtx_ratio", float("nan"))):
        f = cli.call_async(SetParametersAtomically.Request(parameters=[Parameter(name, value=value).to_parameter_msg()]))
        graph.until(f.done, 15, "reply")
        assert not f.result().result.successful, name
        assert f.result().result.reason


# ---------------------------------------------------------------- stop latching and ordering

def test_a_later_handover_does_not_clear_a_stop(graph):
    """Crash loop without a backup (stop), then another node hands over to its backup (degraded)."""
    modes, stop = watch_modes(graph)
    graph.healer(FAST + demo("bad", "/bad", tag=graph.tmp).replace("@helix_demo/demo_node", "/bin/false")
                 + demo("cam", "/cam", tag=graph.tmp, keys="fallback=cam_b") + demo("cam_b", "/cam", tag=graph.tmp, keys="autostart=0"))
    graph.until(lambda: any("SAFE_STOP bad" in m for m in texts(modes)), 60, "stop")
    t = time.monotonic()
    for _ in range(2):  # two quick deaths: crash loop, hand over to cam_b
        n = len(graph.kinds("exit"))
        os.kill(pid_of(graph, "cam"), signal.SIGKILL)
        graph.until(lambda n=n: len(graph.kinds("exit")) > n, 15, "exit")
        graph.spin(0.5)
    graph.until(lambda: any(e["node"] == "cam" for e in graph.kinds("fallback")), 40, "hand-over")
    graph.spin(1)
    seen = []  # a subscriber that arrives now must see the stop
    graph.node.create_subscription(String, "/helix/mode", lambda m: seen.append((0, m.data)), LATCHED)
    graph.until(lambda: seen, 15, "the latched mode")
    assert "SAFE_STOP bad" in seen[-1][1]
    assert not [v for s, v in stop if s > t and not v]


def test_a_stop_survives_a_killed_healer(graph):
    modes, stop = watch_modes(graph)
    latch = graph.tmp / "stop.latch"
    good = FAST + demo("ctl", "/x", tag=graph.tmp)
    bad = good.replace("@helix_demo/demo_node", "/bin/false")
    p = graph.healer(bad, stop_latch_file=latch)
    graph.until(lambda: "SAFE_STOP ctl" in texts(modes), 40, "stop")
    p.kill()
    t = time.monotonic()
    p = graph.healer(good, stop_latch_file=latch)  # the fault does not come back by itself
    graph.spin(10)
    assert texts([m for m in modes if m[0] > t]) == ["SAFE_STOP ctl"]
    after = [v for s, v in stop if s > t + 0.2]
    assert after and all(after)
    # Release: stop HELIX, delete the file, start again.
    p.send_signal(signal.SIGINT)
    p.wait(10)
    latch.unlink()
    graph.healer(good, stop_latch_file=latch)
    graph.until(lambda: stop[-1][1] is False and modes[-1][1] == "OK", 40, "release")


def test_a_restarted_healer_does_not_report_ok_without_evidence(graph):
    """The node never publishes. Before: OK on the first message, in the same millisecond."""
    modes, stop = watch_modes(graph)
    graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp).replace("outputs:=[/x]", "outputs:=[/elsewhere]"))
    graph.until(lambda: any("SAFE_STOP" in m for m in texts(modes)), 60, "stop")
    assert texts(modes)[0].startswith("STARTING")
    assert "OK" not in texts(modes)
    assert all(v for _, v in stop)


def test_failed_fallback_is_a_stop(graph):
    modes, _ = watch_modes(graph)
    graph.healer(FAST + demo("a", "/a", tag=graph.tmp, keys="fallback=b").replace("@helix_demo/demo_node", "/bin/false")
                 + "node b autostart=0 lifecycle=1\nout b /a 20\nexec b /bin/false\n")
    # b may also give up on its own first, which reads "SAFE_STOP b,a->b".
    graph.until(lambda: any(m.startswith("SAFE_STOP") and "a->b" in m for m in texts(modes)), 60, "stop")


def test_a_frozen_subscriber_does_not_hold_up_the_stop(graph):
    _, stop = watch_modes(graph)
    sub = graph.run([sys.executable, "-c", "import rclpy;from std_msgs.msg import Bool;rclpy.init();"
                     "n=rclpy.create_node('frozen');n.create_subscription(Bool,'/helix/stop',print,1);rclpy.spin(n)"], "frozen")
    graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp))
    graph.until(lambda: stop and not stop[-1][1], 40, "running")
    graph.until(lambda: len(graph.node.get_subscriptions_info_by_topic("/helix/stop")) == 2, 30, "the second subscriber")
    os.killpg(sub.pid, signal.SIGSTOP)
    t = time.monotonic()
    graph.spin(5)
    got = [s for s, _ in stop if s > t]
    # The subscriber is frozen for all 5 s. The slack is for a loaded machine.
    assert max(b - a for a, b in zip([t] + got, got + [t + 5])) < 1.5


@pytest.mark.parametrize("how", ["fails", "blocks"])
def test_broken_stop_publisher_is_visible_and_recovers(graph, stop_publisher, how):
    """The report must come from another thread: a blocked publisher cannot report itself."""
    _, stop = watch_modes(graph)
    p = graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp), stop_publisher.env)
    settle(graph)
    stop_publisher.set(1 if how == "fails" else 2)
    graph.until(lambda: graph.kinds("heartbeat_stalled"), 15, "report")
    assert "no /helix/stop heartbeat" in p.log.read_text()
    assert how != "fails" or "publishing the stop failed" in p.log.read_text()
    stop_publisher.set(0)
    graph.until(lambda: graph.kinds("heartbeat_ok"), 15, "recovery")
    n = len(stop)
    graph.until(lambda: len(stop) > n + 5, 15, "heartbeats")
    assert p.poll() is None


# ---------------------------------------------------------------- external mux

class Mux:
    """Controller -> twist_mux -> /cmd_vel, with HELIX's stop as a mux lock."""

    def __init__(self, g, latch="", env=None, yaml=MUX_YAML):
        self.g, self.latch, self.env, self.yaml = g, latch, env, yaml
        # Cyclone's receive path can stall inside a process whose clock stepped back, which closes the mux
        # without any help from HELIX. There, only HELIX and the controller see the step.
        self.mux_env = None if CYCLONE else env
        self.vel = g.watch("/cmd_vel", Twist, 10, lambda m: m.linear.x)
        self.modes, self.stop = watch_modes(g)
        self.mux = self.start_mux()
        self.healer = self.start_healer()
        g.until(self.moving, 90, "motion through the mux")

    def start_mux(self):
        return self.g.run([exe("twist_mux", "twist_mux"), "--ros-args", "--params-file", self.yaml, "-r", "cmd_vel_out:=/cmd_vel"], "mux", self.mux_env)

    def start_healer(self):
        spec = (ROOT / "src/helix_healer/config/twist_mux.spec").read_text()
        # The controller here is a Python process, which can take over 5 s to start on a starved machine.
        spec = re.sub(r"(?m)^healer .*$", "healer startup_grace_s=10 verify_s=10", spec)
        cmd = f"exec controller {sys.executable} {HERE}/twist_source.py {self.g.tmp} --ros-args -r out:=/nav/cmd_vel"
        args = {"stop_latch_file": self.latch} if self.latch else {}
        return self.g.healer(re.sub(r"(?m)^exec controller .*$", cmd, spec), self.env, **args)

    def moving(self):
        return sum(1 for s, v in self.vel if s > time.monotonic() - 0.5 and v != 0) >= 5

    def force_stop(self):
        """Kills the controller until HELIX gives up. Returns the time the stop was published."""
        def stopped():
            return next((s for s, x in self.modes if "SAFE_STOP" in x), None)
        for _ in range(12):
            if stopped():
                return stopped()
            n = len(self.g.kinds("spawn"))
            try:
                os.kill(pid_of(self.g, "controller"), signal.SIGKILL)
            except ProcessLookupError:
                pass
            end = time.monotonic() + 8
            while time.monotonic() < end and len(self.g.kinds("spawn")) == n and not stopped():
                self.g.spin(0.1)
        raise AssertionError("no stop\n" + self.g.tail())

    def add_teleop(self):
        """A second velocity source that HELIX does not manage and that never stops by itself."""
        pub = self.teleop = self.g.node.create_publisher(Twist, "/teleop/cmd_vel", 10)
        msg = Twist()
        msg.linear.x = 0.7
        self.g.node.create_timer(0.05, lambda: pub.publish(msg))
        self.g.until(lambda: self.vel[-1][1] == 0.7, 20, "teleop through the mux")

    def silent_after(self, t0, within, hold):
        """Time from t0 to the last command that got through. Fails if one arrives after `within`."""
        self.g.spin(within + hold)
        late = [s - t0 for s, _ in self.vel if s > t0]
        last = max(late, default=0.0)
        assert last <= within, f"/cmd_vel still active {last:.2f} s after the event\n{self.g.tail()}"
        return last


def test_mux_stop_reaches_the_command_topic(graph, record_property):
    """No motion before evidence, and a SAFE_STOP closes the mux although other velocity keeps coming."""
    m = Mux(graph)
    # The two arrive on different subscriptions, so allow for their order in this process.
    assert m.vel[0][0] >= next(s for s, v in m.stop if not v) - 0.2, "a command passed before HELIX released the lock"
    m.add_teleop()
    t = m.force_stop()
    record_property("stop_to_silence_s", m.silent_after(t, 1.0, 2))
    graph.until(lambda: graph.kinds("stop_effective"), 10, "the effect report")
    assert not graph.kinds("stop_ignored")


@pytest.mark.parametrize("sig", [signal.SIGKILL, signal.SIGSTOP])
def test_mux_locks_when_the_healer_goes_silent(graph, sig, record_property):
    m = Mux(graph)
    t = time.monotonic()
    os.kill(m.healer.pid, sig)
    record_property("silence_to_lock_s", m.silent_after(t, 1.0, 2))


def test_mux_stays_locked_across_restarts_during_a_stop(graph):
    latch = graph.tmp / "stop.latch"
    m = Mux(graph, latch)
    m.add_teleop()  # velocity keeps coming, so silence means the lock holds
    m.healer.kill()
    latch.write_text("controller\n")  # what the healer writes when it stops
    m.start_healer()
    t = time.monotonic()
    m.silent_after(t, 1.0, 12)
    os.kill(m.mux.pid, signal.SIGKILL)  # the mux forgets everything it knew
    graph.until(lambda: not m.teleop.get_subscription_count(), 40, "the old mux to leave the graph")
    m.mux = m.start_mux()
    n = len(m.vel)
    graph.until(lambda: "/helix/stop" in m.mux.log.read_text(), 20, "the new mux")
    teleop = graph.until(lambda: m.teleop.get_subscription_count(), 20, "the new mux to read teleop")
    graph.spin(3)
    assert teleop and len(m.vel) == n


def test_unexpected_publisher_is_reported(graph):
    diag = graph.watch("/diagnostics", DiagnosticArray, QoSProfile(depth=10),
                       lambda a: {s.name: (s.level, s.message) for s in a.status})
    m = Mux(graph)
    assert not graph.kinds("command_conflict")
    rogue = graph.node.create_publisher(Twist, "/cmd_vel", 10)  # goes around the mux
    ev = graph.until(lambda: graph.kinds("command_conflict"), 15, "report")
    assert "/cmd_vel unexpected publisher /observer" in ev[0]["detail"]
    graph.until(lambda: diag[-1][1].get("helix_healer: command /cmd_vel", (b"",))[0] == b"\x02", 15, "diagnostics")
    graph.node.destroy_publisher(rogue)
    graph.until(lambda: graph.kinds("command_owner_ok"), 30, "all clear")
    graph.until(m.moving, 15, "motion")


def test_stop_that_the_mux_ignores_is_an_error(graph):
    """The lock ranks below teleop, a plausible misconfiguration: the stop is sent and has no effect."""
    weak = graph.tmp / "weak.yaml"
    weak.write_text(MUX_YAML.read_text().replace("priority: 255", "priority: 100"))
    m = Mux(graph, yaml=weak)
    m.add_teleop()
    m.force_stop()
    ev = graph.until(lambda: graph.kinds("stop_ignored"), 15, "report")
    assert "/cmd_vel" in ev[0]["detail"]
    assert "STOP NOT EFFECTIVE" in m.healer.log.read_text()
    assert not graph.kinds("stop_effective")


def test_second_healer_cannot_talk_over_a_stop(graph):
    m = Mux(graph)
    other = graph.run([exe("helix_healer", "helix_healer_node"), "--ros-args", "-r", "__node:=helix_healer_2", "-p",
                       f"spec:={graph.tmp / 'test.spec'}", "-p", f"log_dir:={graph.tmp}/logs2"], "second")
    graph.until(lambda: "another node publishes /helix/stop" in m.healer.log.read_text(), 30, "the first to notice")
    graph.until(lambda: "another node publishes /helix/stop" in other.log.read_text(), 30, "the second to notice")
    # Both assert stop for as long as they see each other.
    m.silent_after(time.monotonic(), 1.0, 6)
    other.send_signal(signal.SIGINT)
    other.wait(10)
    graph.until(m.moving, 90, "motion after the second healer left")


# ---------------------------------------------------------------- clocks

def settle(g):
    """The healer has seen every output flow past its startup grace, on its own evidence."""
    stop = g.seen["/helix/stop"]
    g.until(lambda: stop and not stop[-1][1], 40, "the healer to release the stop")


def repairs(g):
    return [(e["node"], e["fault"]) for e in g.kinds("act", "given_up")]


def detects_a_hang(g, within=15.0):
    os.kill(pid_of(g, "ctl"), signal.SIGSTOP)
    t = time.monotonic()
    # The label may be hang or degraded, whichever limit the silence crosses first. Being seen is the point.
    g.until(lambda: any(n == "ctl" for n, _ in repairs(g)), within, "hang detection")
    return time.monotonic() - t


def beats_after(g, stop, seconds):
    t = time.monotonic()
    g.spin(seconds)
    got = [s for s, _ in stop if s > t]
    assert len(got) >= 5 * seconds, f"{len(got)} heartbeats in {seconds} s"


def test_wall_clock_step_forward(graph, wall_clock, record_property):
    """Every process sees the step. Nothing healthy is repaired, the heartbeat goes on, a hang is still found."""
    _, stop = watch_modes(graph)
    graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp), wall_clock.env)
    settle(graph)
    wall_clock.step(300)
    beats_after(graph, stop, 5)
    assert repairs(graph) == []
    assert "stepped by +300" in graph.kinds("clock_step")[0]["detail"]
    record_property("detect_s", detects_a_hang(graph))


def test_wall_clock_step_back_does_not_mute_the_healer(graph, wall_clock, record_property):
    """Before, with Cyclone DDS: the executor slept for the whole step, so no fault was seen for 300 s.

    Cyclone's own threads still sleep that long, so finding a restarted node again takes seconds. It
    must end in a healthy node or a stop, never in silence. Fast DDS has no such stall.
    """
    modes, stop = watch_modes(graph)
    diag = graph.watch("/diagnostics", DiagnosticArray, QoSProfile(depth=10), lambda a: {s.name: s.level for s in a.status})
    graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp), wall_clock.env)
    settle(graph)
    # The node hangs just before the step: a message after it would wake the healer and hide the bug.
    os.kill(pid_of(graph, "ctl"), signal.SIGSTOP)
    t = time.monotonic()
    graph.spin(0.05)
    wall_clock.step(-300)
    graph.until(lambda: repairs(graph), 15, "hang detection")
    record_property("detect_s", time.monotonic() - t)
    beats_after(graph, stop, 5)
    assert "stepped by -300" in graph.kinds("clock_step")[0]["detail"]
    # Rediscovery can end just after the verification deadline, so look at the state, not for "verified".
    graph.until(lambda: "SAFE_STOP ctl" in texts(modes) or (diag and diag[-1][1].get("helix_healer: ctl") == b"\x00"), 90,
                "a stop or a healthy node")


def test_wall_clock_step_back_with_a_mux(graph, wall_clock, record_property):
    """A stop raised after the step still closes the mux."""
    m = Mux(graph, env=wall_clock.env)
    m.add_teleop()
    wall_clock.step(-300)
    graph.spin(3)
    graph.until(m.moving, 15, "motion after the step")
    record_property("stop_to_silence_s", m.silent_after(m.force_stop(), 1.0, 2))


def test_wall_clock_step_back_then_healer_dies(graph, wall_clock, record_property):
    m = Mux(graph, env=wall_clock.env)
    m.add_teleop()
    wall_clock.step(-300)
    graph.spin(3)
    graph.until(m.moving, 15, "motion after the step")
    t = time.monotonic()
    m.healer.kill()
    record_property("silence_to_lock_s", m.silent_after(t, 1.0, 2))


@pytest.mark.skipif(CYCLONE, reason="a stepped twist_mux can also stall inside Cyclone DDS, which hides its own flaw")
def test_known_gap_step_back_reopens_a_mux_whose_healer_is_dead(graph, wall_clock):
    """twist_mux times its locks with the wall clock. HELIX dies, the lock expires, the mux closes; then
    a step back makes the last "no stop" look recent again and the mux opens for the length of the step.
    HELIX is dead, so it cannot help. If this test fails, twist_mux has changed: update the docs."""
    m = Mux(graph, env=wall_clock.env)
    m.add_teleop()
    t = time.monotonic()
    m.healer.kill()
    m.silent_after(t, 1.0, 1)
    wall_clock.step(-300)
    graph.until(m.moving, 15, "the gap")


@pytest.mark.parametrize("clock", ["none", "paused", "jumping"])
def test_use_sim_time(graph, clock, record_property):
    _, stop = watch_modes(graph)
    pub = graph.node.create_publisher(Clock, "/clock", 10)
    n = [0]

    def tick():
        n[0] += 1
        c = Clock()
        c.clock.sec = 1000 if clock == "paused" else [5000, 10, 900000][n[0] // 20 % 3]
        pub.publish(c)

    if clock != "none":
        graph.node.create_timer(0.05, tick)
    graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp), use_sim_time="true")
    settle(graph)
    graph.spin(5)
    assert repairs(graph) == []
    record_property("detect_s", detects_a_hang(graph))


def test_healer_paused_does_not_blame_healthy_nodes(graph, record_property):
    """SIGSTOP the healer for 6 s (a stalled host): the lost time is its own, not the nodes'."""
    graph.without_shared_memory()
    _, stop = watch_modes(graph)
    p = graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp) + demo("cam", "/cam", 30, tag=graph.tmp))
    settle(graph)
    graph.spin(3)
    os.kill(p.pid, signal.SIGSTOP)
    graph.spin(6)
    os.kill(p.pid, signal.SIGCONT)
    graph.spin(8)  # past the renewed startup grace, so the outputs are judged again
    assert repairs(graph) == []
    record_property("detect_s", detects_a_hang(graph))


# ---------------------------------------------------------------- process death

def test_nothing_outlives_a_killed_healer(graph):
    p = graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp))
    graph.until(lambda: graph.kinds("spawn"), 20, "spawn")
    graph.until(lambda: graph.node.count_publishers("/x"), 30, "the node to run")
    child = pid_of(graph, "ctl")
    assert Path(f"/proc/{child}").exists()
    p.kill()
    p.wait()

    def gone():
        try:
            return Path(f"/proc/{child}/stat").read_text().rsplit(")", 1)[1].split()[0] == "Z"
        except OSError:
            return True
    graph.until(gone, 15, "the managed node to exit")


def test_diagnostics_level_of_a_healthy_node_is_ok(graph):
    diag = graph.watch("/diagnostics", DiagnosticArray, QoSProfile(depth=10), lambda a: {s.name: s.level for s in a.status})
    graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp))
    graph.until(lambda: diag and diag[-1][1].get("helix_healer: ctl") == b"\x00", 40, "level OK")


def test_study_binary_interface_is_unchanged():
    out = subprocess.run([exe("helix_healer", "helix_healer_node"), "--build-info"], capture_output=True, text=True, check=True)
    assert '"commit"' in out.stdout
