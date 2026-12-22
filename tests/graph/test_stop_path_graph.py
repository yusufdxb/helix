"""Does a stop hold when a process on its path dies, freezes or restarts, and is it delivered after a clock step?

Two separate claims: the healer keeps publishing (publisher side), and the stop takes effect at the
mux output or arrives in another process (receiver side). Only the second one matters to a robot.
"""

import os
import signal
import sys
import time

import pytest
from conftest import HERE, Shim, exe
from geometry_msgs.msg import Twist
from test_healer_graph import CYCLONE, FAST, Mux, demo, pid_of, settle, texts, watch_modes


def stopped_mux(g, latch):
    """A latched stop at a mux that another velocity source keeps feeding."""
    m = Mux(g, latch)
    m.add_teleop()
    m.force_stop()
    g.until(lambda: m.vel[-1][0] < time.monotonic() - 1.0, 15, "the mux output to go silent")
    return m


def assert_closed(g, m, seconds):
    n = len(m.vel)
    g.spin(seconds)
    assert len(m.vel) == n, f"{len(m.vel) - n} velocity commands got through during a stop\n{g.tail()}"


@pytest.mark.parametrize("who", ["healer", "mux"])
@pytest.mark.parametrize("how", ["dies", "freezes", "restarts"])
def test_a_stop_holds_when_a_process_fails(graph, who, how):
    m = stopped_mux(graph, graph.tmp / "stop.latch")
    p = getattr(m, who)
    if how == "freezes":
        os.kill(p.pid, signal.SIGSTOP)
        assert_closed(graph, m, 4)
        os.kill(p.pid, signal.SIGCONT)
        assert_closed(graph, m, 4)
        return
    p.kill()
    p.wait()
    assert_closed(graph, m, 4)
    if how == "dies":
        return
    if who == "healer":
        new = m.start_healer()
        graph.until(lambda: "still latched" in new.log.read_text(), 20, "the new healer")
        assert_closed(graph, m, 14)  # longer than the 10 s it takes to prove the controller works again
    else:
        new = m.start_mux()
        graph.until(lambda: "/helix/stop" in new.log.read_text(), 20, "the new mux")
        assert_closed(graph, m, 6)


def test_a_stop_holds_when_the_controller_comes_back(graph):
    """Someone else restarts the controller HELIX gave up on."""
    m = stopped_mux(graph, graph.tmp / "stop.latch")
    graph.run([sys.executable, HERE / "twist_source.py", graph.tmp, "--ros-args", "-r", "out:=/nav/cmd_vel"], "controller")
    graph.until(lambda: graph.node.count_publishers("/nav/cmd_vel"), 30, "the controller")
    assert_closed(graph, m, 4)


def test_known_gap_without_a_latch_file_a_healer_restart_releases_the_stop(graph):
    m = stopped_mux(graph, "")
    m.healer.kill()
    m.healer.wait()
    assert_closed(graph, m, 3)
    m.start_healer()
    graph.until(m.moving, 60, "the gap")


def test_known_gap_the_last_command_before_a_stop_is_motion(graph):
    """A closed mux says nothing, so what the base heard last is still a motion command. Only a timeout
    in the base driver turns that into a stop. HELIX has no process there."""
    m = stopped_mux(graph, "")
    assert m.vel[-1][1] != 0


def second_healer(g, latch):
    """Same job as the first, already running next to it. It keeps no events, so only the first is killed."""
    return g.run([exe("helix_healer", "helix_healer_node"), "--ros-args", "-r", "__node:=helix_healer_2", "-p",
                  f"spec:={g.tmp / 'test.spec'}", "-p", f"log_dir:={g.tmp}/logs2", "-p", f"stop_latch_file:={latch}"], "second")


def test_a_stop_outlives_its_healer_when_another_shares_the_file(graph):
    """Before: the second healer read the file only at startup. When it no longer saw the first one, it
    returned to its own OK and the mux opened with the stop still in the file."""
    latch = graph.tmp / "stop.latch"
    m = Mux(graph, latch)
    m.add_teleop()
    other = second_healer(graph, latch)
    graph.until(lambda: "another node publishes /helix/stop" in other.log.read_text(), 30, "the second healer")
    graph.until(lambda: texts(m.modes).count("OK") >= 2, 40, "the second healer to be ready")
    m.force_stop()
    graph.until(lambda: m.vel[-1][0] < time.monotonic() - 1.0, 15, "silence")
    m.healer.kill()
    m.healer.wait()
    n = len(m.vel)
    graph.until(lambda: "only publisher of /helix/stop again" in other.log.read_text(), 60, "the first to leave the graph")
    graph.spin(4)
    assert len(m.vel) == n, "motion resumed although the stop is still latched"
    assert latch.read_text() == "controller\n"
    assert "a stop is latched in" in other.log.read_text()


@pytest.mark.parametrize("how", ["file appears", "directory vanishes"])
def test_a_running_healer_obeys_its_latch_file(graph, how):
    """No other healer in sight: whoever wrote the file, at whatever moment, the next heartbeat is a stop."""
    latch = graph.tmp / "latch" / "stop.latch"
    m = Mux(graph, latch)
    m.add_teleop()
    t = time.monotonic()
    if how == "file appears":
        latch.write_text("someone\n")
    else:
        latch.parent.rmdir()
    m.silent_after(t, 1.5, 3)


def test_a_silent_command_topic_that_was_never_heard_proves_nothing(graph):
    """The owner exists but has not sent anything since HELIX can hear it."""
    graph.node.create_publisher(Twist, "/cmd_vel", 10)
    graph.healer(FAST + "command /cmd_vel observer\n" + demo("ctl", "/x", tag=graph.tmp))
    watch_modes(graph)
    settle(graph)
    while not graph.kinds("given_up"):  # a crash loop is a stop at once
        try:
            os.kill(pid_of(graph, "ctl"), signal.SIGKILL)
        except ProcessLookupError:
            pass
        graph.spin(0.3)
    graph.until(lambda: graph.kinds("stop_unproven"), 20, "the report")
    assert not graph.kinds("stop_effective")


def gaps(times, start, end):
    t = [start] + [x for x in times if start < x < end] + [end]
    return max(b - a for a, b in zip(t, t[1:]))


def test_delivery_after_a_step_back(graph, record_property):
    """Healer, node and receiver all see the step."""
    clock = Shim(graph.tmp, "clockshim", "CLOCKSHIM_FILE")
    pub = Shim(graph.tmp, "pubshim", "PUBSHIM_FILE")
    env = {**clock.env, **pub.env, "LD_PRELOAD": f"{clock.env['LD_PRELOAD']}:{pub.env['LD_PRELOAD']}",
           "PUBSHIM_LOG": f"{graph.tmp}/sent"}
    watch_modes(graph)
    graph.run([sys.executable, HERE / "receiver.py", graph.tmp / "got"], "receiver",
              {**env, "LD_PRELOAD": clock.env["LD_PRELOAD"]})
    graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp), env)
    settle(graph)
    got = graph.tmp / "got"
    graph.until(lambda: got.exists() and len(got.read_text().splitlines()) > 20, 30, "the receiver")
    before = time.monotonic()
    clock.set(int(-300e9))
    graph.spin(12)
    end = time.monotonic()
    sent = [float(x) for x in (graph.tmp / "sent").read_text().split()]
    recv = [float(x.split()[0]) for x in got.read_text().splitlines()]
    record_property("publish_gap_s", gaps(sent, before, end))
    record_property("delivery_gap_s", gaps(recv, before, end))
    assert gaps(recv, before, end) < 2
    assert gaps(sent, before, end) < 2


@pytest.mark.skipif(CYCLONE, reason="with Cyclone DDS a stepped twist_mux can stall closed, which proves nothing")
def test_stop_at_the_moment_of_a_step_back(graph, wall_clock, record_property):
    """Every process including the mux sees the step. The stop is raised within a fraction of a second of
    it, while the mux's own lock timeout is blind, so only delivery of the stop itself can close it."""
    m = Mux(graph, env=wall_clock.env)
    m.add_teleop()
    for _ in range(2):  # one more quick death makes a crash loop, which HELIX answers with a stop at once
        n = len(graph.kinds("spawn"))
        os.kill(pid_of(graph, "controller"), signal.SIGKILL)
        graph.until(lambda n=n: len(graph.kinds("spawn")) > n, 15, "the restart")
    wall_clock.step(-300)
    stepped = time.monotonic()
    os.kill(pid_of(graph, "controller"), signal.SIGKILL)
    graph.until(lambda: "SAFE_STOP" in texts(m.modes)[-1], 15, "the stop")
    t = next(s for s, x in m.modes if "SAFE_STOP" in x)
    record_property("step_to_stop_s", t - stepped)
    record_property("stop_to_silence_s", m.silent_after(t, 6.0, 3))
    assert "SAFE_STOP" in texts(m.modes)[-1]
