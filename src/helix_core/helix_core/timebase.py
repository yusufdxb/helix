"""Clocks for durations: cooldowns, timeouts, clear windows and timers.

A node's clock is the wall clock unless use_sim_time is set, and the wall
clock steps: NTP corrects it, a board without an RTC battery boots in the past
and jumps when the network appears. A duration measured on it is then wrong by
the size of the step. A step back also stalls timers in two ways: an rclpy
timer on the node clock does not fire until the clock catches up, and with
CycloneDDS an executor that is already waiting sleeps through the step, even
for a steady-clock timer, because the wait has an absolute wall-clock deadline.
So nothing in HELIX measures a duration on the wall clock, and SteadyTimer
wakes the executor from a thread of its own.

Under use_sim_time, ElapsedClock and create_elapsed_timer follow /clock.
SENSE's gates and windows and RECOVER always use the steady clock, so only a
bag replayed at normal speed keeps the timing between the stages it had live.

Message timestamps are not durations: keep those on the wall or ROS clock.
"""
import threading
import time
from typing import Callable, Optional, Tuple


class ElapsedClock:
    """Seconds elapsed since the first call to now(); never goes backwards.

    Follows /clock while use_sim_time is active and CLOCK_MONOTONIC otherwise.
    When /clock jumps back, the time between the last call before the jump and
    the first call after it counts as zero. A forward jump in /clock counts as
    elapsed time, except the first message, which moves it from 0 to the bag's
    epoch.
    """

    def __init__(self, node) -> None:
        self._node = node
        self._lock = threading.Lock()
        self._elapsed = 0.0
        self._last: Optional[Tuple[bool, float]] = None

    def now(self) -> float:
        clock = self._node.get_clock()
        with self._lock:
            sim = clock.ros_time_is_active
            reading = clock.now().nanoseconds / 1e9 if sim else time.monotonic()
            if self._last is not None:
                last_sim, last_reading = self._last
                if sim == last_sim and not (sim and last_reading == 0.0):
                    self._elapsed += max(0.0, reading - last_reading)
            self._last = (sim, reading)
            return self._elapsed


class SteadyThread:
    """Calls ``tick`` every ``period_sec`` on a thread, whatever the wall clock does.

    ``tick`` runs on that thread. An exception is passed to ``on_error`` and
    the thread carries on; without ``on_error`` it ends the thread.
    """

    def __init__(self, period_sec: float, tick: Callable[[], None],
                 on_error: Optional[Callable[[Exception], None]] = None) -> None:
        self._period = period_sec
        self._tick = tick
        self._on_error = on_error
        self._stopped = False
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        due = time.monotonic() + self._period
        while True:
            # Not Event.wait(): before Python 3.11 its timeout is an absolute
            # wall-clock deadline. time.sleep() is relative or monotonic.
            time.sleep(max(0.0, due - time.monotonic()))
            if self._stopped:
                return
            try:
                self._tick()
            except Exception as exc:
                if self._stopped or self._on_error is None:
                    return
                self._on_error(exc)
            # After an overrun, skip the missed ticks instead of bursting.
            due = max(due + self._period, time.monotonic())

    def stop(self, timeout_sec: float = 1.0) -> None:
        """Stop and wait for a running tick; safe to call from the tick itself."""
        self._stopped = True
        if threading.current_thread() is self._thread:
            return
        deadline = time.monotonic() + timeout_sec
        while self._thread.is_alive() and time.monotonic() < deadline:
            time.sleep(0.001)


class SteadyTimer:
    """A timer on the steady clock whose callback runs in the node's executor.

    A thread triggers a guard condition, which wakes the executor even from a
    wait that a clock step has prolonged.
    """

    def __init__(self, node, period_sec: float, callback: Callable[[], None]) -> None:
        self._node = node
        self._guard = node.create_guard_condition(callback)
        # The trigger raises once the node is destroyed, which ends the thread.
        self._thread = SteadyThread(period_sec, self._guard.trigger)

    def cancel(self) -> None:
        """Stop for good and release the guard condition."""
        self._thread.stop()
        if self._guard is not None:
            self._node.destroy_guard_condition(self._guard)
            self._guard = None


def create_elapsed_timer(node, period_sec: float, callback: Callable[[], None]):
    """A timer on /clock if use_sim_time is active now, otherwise a SteadyTimer.

    Release it with stop_timer().
    """
    if node.get_clock().ros_time_is_active:
        return node.create_timer(period_sec, callback)
    return SteadyTimer(node, period_sec, callback)


def stop_timer(node, timer) -> None:
    """Cancel and release a timer from create_elapsed_timer()."""
    timer.cancel()
    if not isinstance(timer, SteadyTimer):
        node.destroy_timer(timer)
