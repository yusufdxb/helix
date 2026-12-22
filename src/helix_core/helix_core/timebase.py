"""Clocks for durations: cooldowns, timeouts, clear windows and timers.

A node's clock is the wall clock unless use_sim_time is set, and the wall
clock steps: NTP corrects it, a board without an RTC battery boots in the past
and jumps when the network appears. A duration measured on it is then wrong by
the size of the step, and an rclpy timer on it stops firing until the clock
catches up. So nothing in HELIX measures a duration on the wall clock.

Under use_sim_time the node clock is /clock, and durations should follow it so
that a bag replayed at any rate behaves as it did live. /clock also jumps back
when a bag loops, which ElapsedClock absorbs.

Message timestamps are not durations: keep those on the wall or ROS clock.
"""
import threading
import time
from typing import Callable, Optional, Tuple

from rclpy.clock import Clock, ClockType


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


def create_elapsed_timer(node, period_sec: float, callback: Callable[[], None]):
    """node.create_timer() that a wall-clock step cannot stall.

    Runs on /clock if use_sim_time is active when the timer is created,
    otherwise on the steady clock.
    """
    if node.get_clock().ros_time_is_active:
        return node.create_timer(period_sec, callback)
    return create_steady_timer(node, period_sec, callback)


def create_steady_timer(node, period_sec: float, callback: Callable[[], None]):
    """Timer on the steady clock even under use_sim_time.

    For signs of life: a paused or slow simulation is not a dead process.
    """
    return node.create_timer(
        period_sec, callback, clock=Clock(clock_type=ClockType.STEADY_TIME))
