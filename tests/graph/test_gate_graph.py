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
from pathlib import Path

import pytest
from conftest import HERE, exe
from geometry_msgs.msg import Twist
from helix_msgs.msg import GateState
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
          "cruise, everything frozen 1 s", "stop, supervisor and gate restarted, stop forgotten", "cruise, supervisor goes inactive",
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

def gate(g, *params, name="helix_gate"):
    return g.run([exe("helix_gate", name), "--ros-args", *(x for p in params for x in ("-p", p))], name)


def standin(g, *args, env=None):
    return g.run([exe("helix_gate", "gate_standin"), *args], args[0], env)


def release(g):
    return subprocess.run([exe("helix_gate", "helix_gate_release"), "--yes"], env=g.env, capture_output=True, text=True, timeout=80)


def states(g):
    return g.watch("/helix_gate/state", GateState, 10, lambda m: m)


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
    gate(graph)
    gate(graph, name="helix_gate_watch")
    standin(graph, "sup", "/helix/stop", graph.tmp / "sup.txt")
    ready(graph, rec)
    r = release(graph)
    assert r.returncode == 0, r.stdout + r.stderr
    nav = standin(graph, "nav", "/cmd_vel_in", "0.3", graph.tmp / "nav.txt", env={"VX_NOW": "1"})
    graph.until(lambda: any(v == 0.3 for _, v in out), 20, "motion")
    cli = graph.node.create_client(Trigger, "/helix_gate/stop")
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


def test_commands_that_were_sent_long_ago_are_ignored(graph, wall_clock):
    """They arrive now, at the normal rate. Only the time at which they were sent, 10 s ago, tells them from new ones."""
    out, rec = graph.watch("/cmd_vel", Twist, 10, lambda m: m.linear.x), states(graph)
    g = gate(graph)
    gate(graph, name="helix_gate_watch")
    standin(graph, "sup", "/helix/stop", graph.tmp / "sup.txt")
    ready(graph, rec)
    assert release(graph).returncode == 0
    wall_clock.step(-10)
    old = standin(graph, "nav", "/cmd_vel_in", "0.3", graph.tmp / "old.txt", env={"VX_NOW": "1", **wall_clock.env})
    graph.until(lambda: "ignored" in g.log.read_text(), 20, "the warning")
    graph.spin(1)
    assert all(v == 0 for _, v in out)
    old.kill()
    old.wait()
    standin(graph, "nav", "/cmd_vel_in", "0.3", graph.tmp / "nav.txt", env={"VX_NOW": "1"})
    graph.until(lambda: any(v == 0.3 for _, v in out), 20, "motion from commands sent now")


def test_unitree_output_sends_move_and_stopmove_only(graph):
    """Every request that leaves the gate and its watcher, through motion, a stop, the gate's death and its return."""
    api = pytest.importorskip("unitree_api.msg")
    out = graph.watch("/api/sport/request", api.Request, 50, lambda m: (m.header.identity.api_id, m.parameter))
    rec = states(graph)
    args = ("output:=/api/sport/request", "output_type:=unitree_sport")
    g1 = gate(graph, *args)
    gate(graph, *args, name="helix_gate_watch")
    sup = standin(graph, "sup", "/helix/stop", graph.tmp / "sup.txt")
    graph.until(lambda: out, 30, "the first stop")
    ready(graph, rec)
    assert release(graph).returncode == 0
    standin(graph, "nav", "/cmd_vel_in", "0.3", graph.tmp / "nav.txt", env={"VX_NOW": "1"})
    graph.until(lambda: any(a == 1008 for _, (a, _) in out), 20, "a Move")
    g1.kill()
    graph.until(lambda: out[-1][1][0] == 1003, 10, "the watcher's StopMove")
    gate(graph, *args)
    graph.spin(2)
    sup.kill()
    graph.spin(2)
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
    assert release(graph).returncode == 0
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
