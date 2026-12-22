"""Tests for the duration clock and timers, including a real /clock."""
import threading
import time
from types import SimpleNamespace

import pytest
import rclpy
from helix_core.timebase import (
    ElapsedClock,
    SteadyThread,
    SteadyTimer,
    create_elapsed_timer,
)
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock as ClockMsg

from helix_core import timebase


@pytest.fixture
def driven(monkeypatch):
    """An ElapsedClock whose two source clocks are set by hand."""
    src = SimpleNamespace(mono=50.0, ros=0.0, ros_time_is_active=False)
    src.now = lambda: SimpleNamespace(nanoseconds=int(src.ros * 1e9))
    monkeypatch.setattr(timebase, "time", SimpleNamespace(monotonic=lambda: src.mono))
    return src, ElapsedClock(SimpleNamespace(get_clock=lambda: src))


def test_follows_monotonic_and_ignores_ros_time_without_sim_time(driven):
    src, clock = driven
    start = clock.now()
    src.ros, src.mono = -3600.0, 52.5
    assert clock.now() - start == pytest.approx(2.5)


def test_follows_sim_time_and_absorbs_backward_jumps(driven):
    src, clock = driven
    src.ros_time_is_active, src.ros = True, 1000.0
    start = clock.now()
    src.mono += 99.0
    readings = []
    for src.ros in (1004.0, 10.0, 12.0, 10.0, 11.0):
        readings.append(clock.now() - start)
    assert readings == pytest.approx([4.0, 4.0, 6.0, 6.0, 7.0])


def test_first_clock_message_and_source_switch_add_nothing(driven):
    src, clock = driven
    start = clock.now()
    src.ros_time_is_active = True
    clock.now()
    src.ros = 1.79e9
    assert clock.now() == start
    src.ros += 1.0
    assert clock.now() - start == pytest.approx(1.0)


def test_timers_follow_a_real_clock_topic_across_pause_and_loop():
    """Elapsed timers replay with the bag; steady timers show the process is alive."""
    node = rclpy.create_node(
        "timebase_sim", parameter_overrides=[Parameter("use_sim_time", value=True)])
    source = rclpy.create_node("timebase_clock_source")
    pub = source.create_publisher(ClockMsg, "/clock", 10)
    count = {"elapsed": 0, "steady": 0}
    create_elapsed_timer(node, 1.0, lambda: count.update(elapsed=count["elapsed"] + 1))
    steady = SteadyTimer(node, 0.05, lambda: count.update(steady=count["steady"] + 1))
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def play(start, sim_seconds):
        """Publish /clock in 0.5 s sim steps, about 20x real time."""
        count.update(elapsed=0, steady=0)
        for i in range(int(sim_seconds * 2)):
            sim = start + i * 0.5
            pub.publish(ClockMsg(clock=rclpy.time.Time(seconds=sim).to_msg()))
            deadline = time.monotonic() + 2.0
            while node.get_clock().now().nanoseconds != int(sim * 1e9):
                assert time.monotonic() < deadline, "/clock not received"
                executor.spin_once(timeout_sec=0.01)
            for _ in range(3):
                executor.spin_once(timeout_sec=0.005)
        return count["elapsed"]

    try:
        deadline = time.monotonic() + 5.0
        while pub.get_subscription_count() < 1:
            assert time.monotonic() < deadline
            time.sleep(0.01)
        play(5000.0, 5)
        assert play(5005.0, 20) == pytest.approx(20, abs=2)

        count.update(elapsed=0, steady=0)  # paused: no /clock
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.02)
        assert count["elapsed"] <= 1
        assert count["steady"] >= 5

        assert play(5000.0, 20) == pytest.approx(20, abs=2)  # the bag looped
    finally:
        steady.cancel()
        executor.remove_node(node)
        node.destroy_node()
        source.destroy_node()


def _wait_for(condition, timeout_sec=2.0):
    deadline = time.monotonic() + timeout_sec
    while not condition() and time.monotonic() < deadline:
        time.sleep(0.005)
    return condition()


def test_steady_thread_survives_errors_and_stops():
    ticks, errors = [], []

    def tick():
        ticks.append(time.monotonic())
        if len(ticks) == 1:
            raise RuntimeError("first tick")

    thread = SteadyThread(0.01, tick, on_error=errors.append)
    assert _wait_for(lambda: len(ticks) >= 5)
    assert [str(e) for e in errors] == ["first tick"]
    thread.stop()
    count = len(ticks)
    time.sleep(0.05)
    assert len(ticks) == count


def test_steady_thread_does_not_burst_after_an_overrun():
    ticks = []

    def tick():
        ticks.append(time.monotonic())
        if len(ticks) == 1:
            time.sleep(0.3)

    thread = SteadyThread(0.05, tick)
    assert _wait_for(lambda: len(ticks) >= 5)
    thread.stop()
    assert ticks[4] - ticks[1] >= 0.1


def test_steady_timer_runs_in_the_executor_and_ends_with_the_node():
    node = rclpy.create_node("timebase_steady")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threads = []
    cancelled = SteadyTimer(node, 0.01, lambda: threads.append("cancelled"))
    cancelled.cancel()
    timer = SteadyTimer(node, 0.02, lambda: threads.append(threading.current_thread()))
    end = time.monotonic() + 0.5
    while time.monotonic() < end:
        executor.spin_once(timeout_sec=0.1)
    assert set(threads) == {threading.current_thread()}
    assert 12 <= len(threads) <= 26
    executor.remove_node(node)
    node.destroy_node()
    assert _wait_for(lambda: not timer._thread._thread.is_alive())


@pytest.fixture
def paused(monkeypatch):
    """An executor whose clocks are set by hand; frozen from 100 s to 107 s."""
    node = rclpy.create_node("timebase_paused")
    executor = timebase._PauseAwareExecutor(node, 0.5)
    executor.watch.stop()
    clock = SimpleNamespace(mono=100.0, wall=5000.0)
    monkeypatch.setattr(timebase, "time", SimpleNamespace(
        monotonic=lambda: clock.mono, time=lambda: clock.wall))
    executor._alive_at = 100.0

    def sent(wall_stamp):
        return executor._sent("sub", {"source_timestamp": int(wall_stamp * 1e9)})

    def freeze(wall_step=0.0, until=107.0):
        clock.mono, clock.wall = until, until + 4900.0 + wall_step
        executor._note_alive()

    def expire():
        for _ in range(200):   # regular signs of life, no new pause
            clock.mono += 0.1
            executor._note_alive()

    freeze.expire = expire
    yield clock, sent, freeze
    executor.shutdown()
    node.destroy_node()


def test_without_a_pause_a_message_is_as_old_as_its_callback(paused):
    _clock, sent, _freeze = paused
    assert sent(4000.0) is None


def test_send_times_during_a_pause_are_recovered(paused):
    _clock, sent, freeze = paused
    sent(5000.0)
    freeze()
    assert sent(5002.0) == pytest.approx(102.0)
    assert sent(5007.0) == pytest.approx(107.0)


def test_another_computers_clock_offset_is_removed(paused):
    _clock, sent, freeze = paused
    sent(5000.0 - 900.0)
    freeze()
    assert sent(5002.0 - 900.0) == pytest.approx(102.0)


@pytest.mark.parametrize("step", [-3600.0, 3600.0])
def test_a_wall_clock_step_stays_within_the_pause(paused, step):
    _clock, sent, freeze = paused
    sent(5000.0)
    freeze(step)
    assert 100.0 <= sent(5002.0) <= 107.0


def test_the_pause_is_forgotten(paused):
    _clock, sent, freeze = paused
    sent(5000.0)
    freeze()
    for until in (110.0, 113.0, 116.0):  # each short pause expires by itself
        freeze(until=until)
    assert sent(5002.0) == pytest.approx(102.0)
    freeze(until=107.0 + timebase.PAUSE_MEMORY_SEC + 1.0)
    assert sent(5002.0) >= 107.0
    freeze.expire()
    assert sent(5002.0) is None


def test_a_second_pause_does_not_hide_the_first(paused):
    _clock, sent, freeze = paused
    sent(5000.0)
    freeze()
    freeze(until=107.5)
    assert sent(5002.0) == pytest.approx(102.0)
