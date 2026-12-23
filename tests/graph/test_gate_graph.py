"""helix_gate against real faults: real processes, real twist_mux, no robot. docs/v3/stop_enforcement.md.

    python3 -m pytest -q tests/graph/test_gate_graph.py

The fault cases are a subset of eval/gate/cases.py. Only cases in which the robot must end up still are used: a loaded
machine can make the gate stop too early, never too late, so these do not depend on the machine's speed.
"""

import json
import os
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest
from conftest import HERE, Shim, exe
from geometry_msgs.msg import Twist
from helix_msgs.msg import GateState, GateWatch
from rclpy.utilities import get_rmw_implementation_identifier
from std_msgs.msg import Bool, String

ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "eval/gate"))
import cases  # noqa: E402
import matrix  # noqa: E402

RMW = "cyclone" if get_rmw_implementation_identifier() == "rmw_cyclonedds_cpp" else "fast"
FAULTS = ["stop, supervisor killed", "stop, supervisor restarted, forgot the stop", "stop, gate restarted",
          "cruise, nav killed, 50 old commands at once", "cruise, mux killed, then a stop", "cruise, supervisor restarted",
          "cruise, gate killed", "cruise, gate frozen 2 s", "cruise, watcher killed", "cruise, driver restarted",
          "cruise, everything frozen 1 s", "cruise, watcher replaced after 0.25 s", "stop, supervisor and gate restarted, stop forgotten", "cruise, supervisor goes inactive",
          "cruise, commands kept back, nav killed, then delivered", "stop, stop signal lost on the way",
          "stop, second supervisor says no stop, the first is killed",
          "cruise, gate frozen, nav and supervisor die meanwhile", "cruise, watcher frozen, gate dies meanwhile",
          "cruise, gate, watcher and supervisor frozen", "cruise, gate, watcher and supervisor frozen, nav and supervisor die meanwhile",
          "stop, gate, watcher and supervisor frozen, supervisor dies meanwhile"]


@pytest.mark.parametrize("name", FAULTS)
def test_the_robot_stays_still_until_a_release(name, monkeypatch):
    # Room for a slow machine. The exact times are measured by the matrix, not here.
    monkeypatch.setitem(cases.CASES[name], "by", min(cases.CASES[name]["by"] + 1.0, cases.END - cases.CASES[name]["hazard"] - 1.0))
    row = matrix.run_case(name, "gate", RMW)
    assert row["ok"], json.dumps(row, indent=1)


@pytest.mark.parametrize("name", list(cases.ORDERS))
def test_no_motion_at_start_up_in_any_order(name):
    row = matrix.run_case(name, "gate", RMW)
    assert row["ok"], json.dumps(row, indent=1)


# ---------------------------------------------------------------- the tools of the matrix

WAITS = re.compile(r" U (\w*(?:timedwait|clockwait|timedlock|clocklock|timedrdlock|timedwrlock|clock_nanosleep))\b")


def test_clock_shim_covers_and_steps_every_wall_clock_wait(tmp_path):
    """A call that the shim misses mixes two clocks, which looks like a middleware fault and is not one."""
    libs = [p for d in ("/opt/ros/humble/lib", "/opt/ros/humble/lib/x86_64-linux-gnu")
            for n in ("fastrtps", "rmw_fastrtps_cpp", "rmw_fastrtps_shared_cpp", "ddsc", "rmw_cyclonedds_cpp", "rclcpp", "rcl", "rcutils")
            if (p := Path(d, f"lib{n}.so")).exists()]
    assert len(libs) >= 7, libs
    used = {m for lib in [*libs, exe("twist_mux", "twist_mux")]
            for m in WAITS.findall(subprocess.run(["nm", "-D", "--undefined-only", str(lib)], capture_output=True, text=True, check=True).stdout)}
    assert "pthread_mutex_timedlock" in used
    shim = matrix.build_shim(tmp_path)
    have = subprocess.run(["nm", "-D", "--defined-only", str(shim)], capture_output=True, text=True, check=True).stdout.split()
    assert used <= set(have), used - set(have)
    prog, steps = tmp_path / "check", tmp_path / "steps"
    subprocess.run(["gcc", "-O1", "-o", str(prog), str(ROOT / "eval/gate/shim_check.c"), "-pthread"], check=True)
    for _ in range(3):  # a starved machine can only make a wait look too long
        steps.write_bytes(bytes(4096))
        r = subprocess.run([str(prog)], env={**os.environ, "LD_PRELOAD": str(shim), "CLOCK_STEPS_FILE": str(steps)}, capture_output=True, text=True)
        if r.returncode == 0:
            break
    assert r.returncode == 0, r.stdout


# ---------------------------------------------------------------- one process each, against the test's own node

# The tests of the review's findings must fail on the code that was reviewed, which used other names:
#   HELIX_GATE_TOPICS=/helix_gate python3 -m pytest ... -k finding      in a workspace with commit 48e2efa
TOPICS = os.environ.get("HELIX_GATE_TOPICS")


def own(what, output="/cmd_vel"):
    return f"{TOPICS or output + '/helix_gate'}/{what}"


def gate(g, *params, name="helix_gate", env=None):
    if name == "helix_gate" and not any(p.startswith("driver_node") for p in params):
        params = (*params, "driver_node:=observer")  # the test's own node listens in place of a driver
    return g.run([exe("helix_gate", name), "--ros-args", *(x for p in params for x in ("-p", p))], name, env)


def watcher(g, *params):
    return gate(g, *params, name="helix_gate_watch")


def standin(g, *args, env=None):
    return g.run([exe("helix_gate", "gate_standin"), *args], args[0], env)


def release(g, *output):
    return subprocess.run([exe("helix_gate", "helix_gate_release"), "--yes", *output], env=g.env, capture_output=True, text=True, timeout=80)


def states(g, output="/cmd_vel"):
    return g.watch(own("state", output), GateState, 10, lambda m: m)


# A slow machine stalls processes for longer than the gate's limits, and the gate then latches, as it should. Tests that
# are not about those limits use long ones, so that they do not depend on the machine.
PATIENT = ("command_timeout_s:=1.5", "supervisor_timeout_s:=2.0", "watch_timeout_s:=2.0", "max_pause_s:=2.0", "settle_s:=2.2")


def released(g, rec, *output):
    """Releases as an operator would: again, if the gate was not steady at that moment."""
    for _ in range(5):
        ready(g, rec)
        r = release(g, *output)
        if r.returncode == 0:
            return
    raise AssertionError(r.stdout + r.stderr)


class Driving:
    """A gate, its watcher, a supervisor and navigation, released and moving. `out` is what the driver hears."""

    def __init__(self, g, *params, gate_env=None, move=True, patient=True):
        self.g = g
        self.out = g.watch("/cmd_vel", Twist, 100, lambda m: m.linear.x)
        self.rec = states(g)
        self.gate = gate(g, *(PATIENT if patient else ()), *params, env=gate_env)
        self.watch = watcher(g, *(["gate_timeout_s:=2.0"] if patient else []))
        self.sup = standin(g, "sup", "/helix/stop", g.tmp / "sup.txt")
        released(g, self.rec)
        if move:
            self.nav = standin(g, "nav", "/cmd_vel_in", "0.3", g.tmp / "nav.txt", env={"VX_NOW": "1"})
            self.moving(20)

    def moving(self, timeout):
        n = len(self.out)
        self.g.until(lambda: any(v != 0 for _, v in self.out[n:]), timeout, "motion")

    def stopped(self, timeout, still=2.0):
        """The driver hears zero within the timeout, as the last word, and nothing else follows."""
        self.g.until(lambda: self.out[-1][1] == 0, timeout, "a stop at the driver")
        n = len(self.out)
        self.g.spin(still)
        assert all(v == 0 for _, v in self.out[n:])


def ready(g, rec, timeout=30):
    g.until(lambda: rec and rec[-1][1].latched and not rec[-1][1].blocking, timeout, "a gate that can be released")


@pytest.mark.parametrize("name,param", [("helix_gate", "command_timeout_s:=.nan"), ("helix_gate", "supervisor_timeout_s:=.inf"),
                                        ("helix_gate", "watch_timeout_s:=0.0"), ("helix_gate", "max_pause_s:=-1.0"),
                                        ("helix_gate", "output:=/cmd_vel_in"), ("helix_gate", "output_type:=lowcmd"),
                                        ("helix_gate_watch", "gate_timeout_s:=.nan")])
def test_a_limit_that_would_switch_a_check_off_is_refused(graph, name, param):
    p = gate(graph, param, name=name)
    graph.until(lambda: p.poll() is not None, 20, "refusal")
    assert p.returncode == 1


@pytest.mark.parametrize("name", ["helix_gate", "helix_gate_watch"])
def test_only_one_instance_and_a_killed_one_leaves_no_lock(graph, name):
    first = gate(graph, name=name)
    graph.until(lambda: graph.node.count_publishers("/cmd_vel") == 1, 30, "the first instance")
    second = gate(graph, name=name)
    graph.until(lambda: second.poll() is not None, 20, "refusal")
    assert second.returncode == 1 and "another instance" in second.log.read_text()
    assert first.poll() is None
    rec = states(graph)
    first.kill()
    first.wait()
    del rec[:]
    third = gate(graph, name=name)
    graph.spin(2)
    assert third.poll() is None, third.log.read_text()
    if name == "helix_gate":  # nothing is kept or shared that could tell it "no stop"
        graph.until(lambda: rec, 20, "its state")
        assert all(m.latched and "start" in m.causes for _, m in rec)


def test_operator_stop_latches_and_the_release_tool_reports(graph):
    from std_srvs.srv import Trigger
    out, rec = graph.watch("/cmd_vel", Twist, 10, lambda m: m.linear.x), states(graph)
    gate(graph, *PATIENT)
    gate(graph, "gate_timeout_s:=2.0", name="helix_gate_watch")
    standin(graph, "sup", "/helix/stop", graph.tmp / "sup.txt")
    released(graph, rec)
    nav = standin(graph, "nav", "/cmd_vel_in", "0.3", graph.tmp / "nav.txt", env={"VX_NOW": "1"})
    graph.until(lambda: any(v == 0.3 for _, v in out), 20, "motion")
    cli = graph.node.create_client(Trigger, own("stop"))
    graph.until(cli.service_is_ready, 20, "the stop service")
    f = cli.call_async(Trigger.Request())
    graph.until(f.done, 10, "the answer")
    graph.until(lambda: rec[-1][1].latched, 10, "the latch")
    graph.spin(0.5)
    n = len(out)
    graph.spin(1.5)
    assert all(v == 0 for _, v in out[n:])
    r = release(graph)
    assert r.returncode == 1 and "still commands motion" in r.stdout
    nav.kill()


# ---------------------------------------------------------------- findings of the independent review of 48e2efa

def test_finding_1_another_gate_does_not_hide_the_death_of_this_one(graph):
    d = Driving(graph)
    gate(graph, "input:=/other_in", "output:=/other_out")
    graph.until(lambda: graph.node.count_publishers("/other_out") == 1, 20, "the other gate")
    graph.spin(1)
    assert d.out[-1][1] != 0
    d.gate.kill()
    d.stopped(8)


def test_finding_1_a_relative_or_remapped_name_is_the_same_output(graph):
    gate(graph)
    graph.until(lambda: graph.node.count_publishers("/cmd_vel") == 1, 30, "the first gate")
    second = gate(graph, "output:=cmd_vel")
    third = graph.run([exe("helix_gate", "helix_gate"), "--ros-args", "-p", "output:=/x", "-r", "/x:=/cmd_vel"], "remapped")
    graph.until(lambda: second.poll() is not None and third.poll() is not None, 20, "both refusals")
    assert second.returncode == third.returncode == 1


def test_finding_2_no_release_while_a_sender_with_a_wrong_clock_commands_motion(graph, wall_clock):
    """Its commands arrive now, stamped 5 s ago. When its clock is corrected nothing may start to move."""
    d = Driving(graph, move=False)
    d.sup.kill()
    d.sup.wait()
    graph.until(lambda: d.rec[-1][1].latched, 10, "the latch")
    d.sup = standin(graph, "sup", "/helix/stop", graph.tmp / "sup.txt")
    wall_clock.step(-5)
    d.nav = standin(graph, "nav", "/cmd_vel_in", "0.3", graph.tmp / "nav.txt", env={"VX_NOW": "1", **wall_clock.env})
    graph.until(lambda: (graph.tmp / "nav.txt").exists(), 20, "navigation")
    graph.spin(3)
    r = release(graph)
    wall_clock.step(0)
    n = len(d.out)
    graph.spin(2)
    assert all(v == 0 for _, v in d.out[n:]), "moved by itself after the clock was corrected"
    assert r.returncode == 1 and "still commands motion" in r.stdout


@pytest.mark.parametrize("gate_fault", ["frozen", "killed"])
def test_finding_3_a_restarted_watcher_stops_a_gate_it_has_never_heard(graph, gate_fault):
    d = Driving(graph)
    d.watch.kill()
    d.watch.wait()
    graph.spin(0.1)
    d.gate.send_signal(signal.SIGSTOP if gate_fault == "frozen" else signal.SIGKILL)
    graph.spin(0.5)
    assert d.out[-1][1] != 0  # nobody was left to stop it
    d.watch = watcher(graph)
    d.stopped(8)
    d.gate.send_signal(signal.SIGCONT)
    graph.spin(1)
    assert d.out[-1][1] == 0


def test_a_watcher_that_starts_first_does_not_prevent_a_start(graph):
    watcher(graph)
    graph.until(lambda: graph.node.count_publishers("/cmd_vel") == 1, 30, "the watcher")
    graph.spin(2)  # longer than its start timeout: it has fired
    graph.watch("/cmd_vel", Twist, 10, lambda m: m.linear.x)
    rec = states(graph)
    gate(graph)
    standin(graph, "sup", "/helix/stop", graph.tmp / "sup.txt")
    released(graph, rec)


@pytest.mark.parametrize("mode", ["before sending", "while sending"])
def test_finding_4_a_freeze_lets_at_most_one_old_command_out(graph, mode, monkeypatch):
    """The gate stalls at the worst moments that exist. Before the last look at the clock: nothing old gets out.
    After it: exactly the one command in its hands, and the stop follows at once."""
    inc = "/opt/ros/humble/include"
    monkeypatch.setenv("C_INCLUDE_PATH", ":".join(f"{inc}/{p}" for p in ("rmw", "rcutils", "rosidl_runtime_c", "rosidl_typesupport_interface")))
    shim = Shim(graph.tmp, "gateshim", "GATESHIM_FILE")
    d = Driving(graph, gate_env=shim.env, patient=False)
    seen = (graph.tmp / "gateshim.value")
    shim.set(2 if mode == "before sending" else 3)
    graph.until(lambda: seen.read_bytes() == bytes(8), 10, "the stall")
    begin = time.monotonic()
    graph.spin(1.5)
    late = [(t, v) for t, v in d.out if t > begin + 0.2]
    old = [t for t, v in late if v != 0]
    assert len(old) == (0 if mode == "before sending" else 1), late
    after = [t for t, v in late if v == 0 and (not old or t >= old[0])]
    assert after and (not old or after[0] - old[0] < 0.5)
    assert "paused" in d.rec[-1][1].causes


@pytest.mark.parametrize("skew", [0.03, -0.2, -30, 30])
def test_finding_5_clocks_that_disagree_change_nothing(graph, wall_clock, skew):
    d = Driving(graph)
    wall_clock.step(skew)
    d.sup.kill()
    d.nav.kill()
    d.sup.wait()
    d.nav.wait()
    d.stopped(10, 0.1)
    standin(graph, "sup", "/helix/stop", graph.tmp / "sup2.txt", env=wall_clock.env)
    released(graph, d.rec)
    standin(graph, "nav", "/cmd_vel_in", "0.3", graph.tmp / "nav2.txt", env={"VX_NOW": "1", **wall_clock.env})
    d.moving(20)
    graph.spin(2)
    assert d.out[-1][1] == 0.3 and not d.rec[-1][1].latched


def test_finding_7_silence_in_motion_needs_a_release_and_silence_after_zero_does_not(graph):
    d = Driving(graph)
    d.nav.send_signal(signal.SIGUSR1)  # the goal is reached: zero
    graph.until(lambda: d.out[-1][1] == 0, 10, "zero")
    graph.spin(0.3)
    d.nav.send_signal(signal.SIGHUP)  # silence
    graph.spin(2.5)  # longer than the gate's command timeout
    assert not d.rec[-1][1].latched and not d.rec[-1][1].passing
    d.nav.send_signal(signal.SIGUSR2)  # the next goal
    d.moving(10)
    d.nav.send_signal(signal.SIGHUP)  # silence in motion
    d.stopped(6, 0.5)
    d.nav.send_signal(signal.SIGUSR2)
    graph.spin(2)
    assert d.out[-1][1] == 0 and "commands_lost" in d.rec[-1][1].causes


def test_another_watcher_latches_without_a_missed_heartbeat(graph):
    """The test speaks as a second, healthy watcher of this gate, so no silence is involved."""
    d = Driving(graph)
    pub = graph.node.create_publisher(GateWatch, own("watch"), 5)
    graph.until(lambda: pub.get_subscription_count() == 1, 20, "the gate")

    def latched():
        now = time.clock_gettime_ns(time.CLOCK_BOOTTIME)
        pub.publish(GateWatch(epoch=1, seq=1, gate=d.rec[-1][1].epoch, boot_ns=now, fired=False))
        return d.rec[-1][1].latched

    graph.until(latched, 5, "the latch")
    assert "watch_changed" in d.rec[-1][1].causes
    graph.spin(0.2)
    d.stopped(5)


def test_a_replaced_watcher_needs_a_release_and_then_does_its_work(graph):
    d = Driving(graph)
    d.watch.kill()
    d.watch.wait()
    d.watch = watcher(graph, "gate_timeout_s:=2.0")
    graph.until(lambda: d.rec[-1][1].latched, 15, "the latch")
    graph.spin(0.2)
    d.stopped(5)
    d.nav.send_signal(signal.SIGUSR1)
    released(graph, d.rec)
    d.nav.send_signal(signal.SIGUSR2)
    d.moving(10)
    d.gate.kill()
    d.stopped(8)


def test_a_driver_must_be_named_or_given_up_knowingly(graph):
    graph.watch("/cmd_vel", Twist, 10, lambda m: m.linear.x)
    p = graph.run([exe("helix_gate", "helix_gate")], "unnamed")
    graph.until(lambda: p.poll() is not None, 20, "refusal")
    assert p.returncode == 1 and "driver_node" in p.log.read_text()
    rec = states(graph)
    gate(graph, "driver_node:=none")
    watcher(graph)
    standin(graph, "sup", "/helix/stop", graph.tmp / "sup.txt")
    released(graph, rec)


def test_finding_9_a_reader_without_a_name_gets_no_motion(graph, monkeypatch):
    inc = "/opt/ros/humble/include"
    monkeypatch.setenv("C_INCLUDE_PATH", ":".join(f"{inc}/{p}" for p in ("rmw", "rcutils", "rosidl_runtime_c", "rosidl_typesupport_interface")))
    shim = Shim(graph.tmp, "gateshim", "GATESHIM_FILE")
    d = Driving(graph, "driver_node:=observer", gate_env=shim.env)
    shim.set(1)
    late = []  # what a driver that has just started would hear
    graph.node.create_subscription(Twist, "/cmd_vel", lambda m: late.append(m.linear.x), 100)
    d.stopped(5)
    assert late and all(v == 0 for v in late)
    assert "driver_changed" in d.rec[-1][1].causes


def test_unitree_output_sends_move_and_stopmove_only(graph):
    """Every request that leaves the gate and its watcher, through motion, a stop, the gate's death and its return."""
    api = pytest.importorskip("unitree_api.msg")
    out = graph.watch("/api/sport/request", api.Request, 50, lambda m: (m.header.identity.api_id, m.parameter))
    rec = states(graph, "/api/sport/request")
    args = ("output:=/api/sport/request", "output_type:=unitree_sport")
    g1 = gate(graph, *PATIENT, *args)
    gate(graph, "gate_timeout_s:=2.0", *args, name="helix_gate_watch")
    sup = standin(graph, "sup", "/helix/stop", graph.tmp / "sup.txt")
    graph.until(lambda: out, 30, "the first stop")
    released(graph, rec, "/api/sport/request")
    standin(graph, "nav", "/cmd_vel_in", "0.3", graph.tmp / "nav.txt", env={"VX_NOW": "1"})
    graph.until(lambda: any(a == 1008 for _, (a, _) in out), 20, "a Move")
    g1.kill()
    graph.until(lambda: out[-1][1][0] == 1003, 10, "the watcher's StopMove")
    gate(graph, *args)
    graph.spin(2)
    sup.kill()
    graph.spin(3)
    ids = [a for _, (a, _) in out]
    assert set(ids) == {1003, 1008}
    assert 1008 not in ids[max(i for i, a in enumerate(ids) if a == 1008) + 1:]
    assert out[-1][1] == (1003, "")
    assert {json.loads(p)["x"] for _, (a, p) in out if a == 1008} == {0.3}


def test_no_source_of_the_gate_names_damp_as_a_request():
    for f in (ROOT / "src/helix_gate").rglob("*"):
        if f.suffix in {".cpp", ".hpp", ".py"} and "test" not in f.parts:
            assert not re.search(r"\b1001\b", f.read_text()), f


def test_real_healer_dies_and_comes_back(graph):
    """The supervisor is helix_healer itself: killed while driving, then started again and OK. Still latched."""
    modes, out, rec = graph.watch("/helix/mode", String), graph.watch("/cmd_vel", Twist, 10, lambda m: m.linear.x), states(graph)
    graph.watch("/helix/stop", Bool)
    tag = str(graph.tmp)
    spec = ("healer startup_grace_s=5 verify_s=5\nnode ctl\nout ctl /x 20\n"
            f"exec ctl @helix_demo/demo_node --ros-args -p rate_hz:=20.0 -p outputs:=[/x] -p tag:={tag}\n")
    gate(graph)
    gate(graph, name="helix_gate_watch")
    healer = graph.healer(spec)
    ready(graph, rec, 60)
    assert modes[-1][1] == "OK"
    released(graph, rec)
    standin(graph, "nav", "/cmd_vel_in", "0.3", graph.tmp / "nav.txt", env={"VX_NOW": "1"})
    graph.until(lambda: any(v == 0.3 for _, v in out), 20, "motion")
    healer.send_signal(signal.SIGKILL)
    graph.until(lambda: rec[-1][1].latched, 10, "the latch")
    n = len(modes)
    graph.healer(spec)
    graph.until(lambda: "OK" in [m for _, m in modes[n:]], 60, "the new healer's OK")
    graph.spin(0.5)
    n = len(out)
    graph.spin(3)
    assert rec[-1][1].latched and all(v == 0 for _, v in out[n:])
    assert "supervisor_lost" in rec[-1][1].causes
