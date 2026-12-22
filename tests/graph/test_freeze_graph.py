"""A HELIX node is frozen (SIGSTOP) for longer than its timeouts and resumed, with messages queued and
sources that died meanwhile. Frozen time is not healthy time, and a queued message is not a fresh one."""

import os
import signal
import time

from conftest import LATCHED, exe
from std_msgs.msg import Bool
from test_healer_graph import FAST, Mux, demo, pid_of, repairs, settle, texts, watch_modes


def freeze(g, proc, seconds, meanwhile=lambda: None):
    """Returns the time of the resume."""
    os.kill(proc.pid, signal.SIGSTOP)
    g.spin(seconds / 2)
    meanwhile()
    g.spin(seconds / 2)
    t = time.monotonic()
    os.kill(proc.pid, signal.SIGCONT)
    return t


def released(stop, since):
    return [round(s - since, 3) for s, v in stop if s > since and not v]


def test_healer_resumed_after_its_source_died_keeps_the_stop(graph):
    """Before: the first heartbeat after the freeze said "no stop", from evidence older than the freeze."""
    modes, stop = watch_modes(graph)
    p = graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp))
    settle(graph)
    t = freeze(graph, p, 3, lambda: os.kill(pid_of(graph, "ctl"), signal.SIGSTOP))
    graph.until(lambda: any(s > t for s, _ in stop), 10, "a heartbeat")
    graph.until(lambda: repairs(graph), 20, "the dead source to be found")
    assert released(stop, t) == []
    graph.until(lambda: released(stop, t) and modes[-1][1] == "OK", 40, "release after the repair")


def test_healer_resumed_with_healthy_sources_releases_again(graph):
    modes, stop = watch_modes(graph)
    graph.without_shared_memory()
    p = graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp))
    settle(graph)
    t = freeze(graph, p, 3)
    graph.until(lambda: released(stop, t), 40, "release")
    assert next(v for s, v in stop if s > t), "the first heartbeat after a freeze must be a stop"
    assert repairs(graph) == []
    assert any(m.startswith("STARTING") for s, m in modes if s > t)


def test_healer_frozen_while_starting_does_not_count_the_freeze_as_grace(graph):
    """The source works, then dies during a freeze that alone is longer than the startup grace."""
    modes, stop = watch_modes(graph)
    p = graph.healer(FAST + demo("ctl", "/x", tag=graph.tmp))
    graph.until(lambda: graph.node.count_publishers("/x") and stop, 20, "the source")
    graph.spin(1)
    t = freeze(graph, p, 7, lambda: os.kill(pid_of(graph, "ctl"), signal.SIGSTOP))
    graph.until(lambda: repairs(graph), 20, "the dead source to be found")
    assert released(stop, t) == []
    assert "OK" not in texts(modes)


def test_healer_frozen_briefly_needs_a_fresh_message(graph):
    """1 s is longer than the 0.5 s a consumer waits. The queue holds messages from before the source died."""
    _, stop = watch_modes(graph)
    p = graph.healer(FAST + demo("ctl", "/x", 100, tag=graph.tmp))
    settle(graph)
    t = freeze(graph, p, 1, lambda: os.kill(pid_of(graph, "ctl"), signal.SIGSTOP))
    graph.until(lambda: repairs(graph), 20, "the dead source to be found")
    assert released(stop, t) == []


def test_a_step_back_during_a_freeze_does_not_make_queued_messages_fresh(graph, wall_clock):
    """Reviewer's case against comparing source stamps: 1.5 s frozen, the source dead, the clock 1 s back."""
    _, stop = watch_modes(graph)
    p = graph.healer(FAST + demo("ctl", "/x", 100, tag=graph.tmp), wall_clock.env)
    settle(graph)

    def meanwhile():
        os.kill(pid_of(graph, "ctl"), signal.SIGSTOP)
        wall_clock.step(-1)
    t = freeze(graph, p, 1.5, meanwhile)
    graph.until(lambda: repairs(graph), 20, "the dead source to be found")
    assert released(stop, t) == []


def test_healer_on_another_clock_releases_after_a_freeze(graph, wall_clock):
    """Its wall clock is 5 s off the sources'. Only the healer sees the shift."""
    _, stop = watch_modes(graph)
    graph.without_shared_memory()
    wall_clock.step(5)
    spec = FAST + demo("ctl", "/x", tag=graph.tmp).replace("exec ctl @helix_demo/demo_node", f"exec ctl /usr/bin/env -u LD_PRELOAD {exe('helix_demo', 'demo_node')}")
    p = graph.healer(spec, wall_clock.env)
    settle(graph)
    t = freeze(graph, p, 1.5)
    graph.until(lambda: released(stop, t), 20, "release")
    assert repairs(graph) == []


def test_queued_motion_is_not_motion_after_the_stop(graph):
    """Frozen before a stop takes effect, HELIX must not report old commands as a stop that failed."""
    m = Mux(graph)
    m.add_teleop()
    rival = graph.node.create_publisher(Bool, "/helix/stop", LATCHED)  # makes HELIX assert stop
    graph.until(lambda: "another node publishes /helix/stop" in m.healer.log.read_text(), 30, "the stop")
    freeze(graph, m.healer, 3)
    graph.spin(3)
    graph.node.destroy_publisher(rival)
    assert not graph.kinds("stop_ignored")


def test_mux_frozen_while_healer_dies_forwards_for_at_most_its_timeout(graph, record_property):
    """twist_mux stamps queued messages when it handles them, so an old "no stop" opens it for up to its
    0.5 s timeout after a resume. HELIX is dead and cannot help; the bound is what can be shown."""
    m = Mux(graph)
    m.add_teleop()
    t = freeze(graph, m.mux, 3, m.healer.kill)
    record_property("forwarded_after_resume_s", m.silent_after(t, 1.5, 3))


