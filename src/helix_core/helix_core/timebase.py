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

A node that was frozen (SIGSTOP, a starved CPU) finds a queue of messages when
it runs again. By callback time they all look fresh. spin() detects the pause,
and sent_at() then tells when the message being handled was sent.
"""
import threading
import time
from typing import Callable, List, Optional, Tuple

from rclpy.executors import SingleThreadedExecutor, await_or_execute

from helix_msgs.msg import FaultEvent

ALIVE_PERIOD_SEC = 0.05
PAUSE_SEC = 0.25          # a longer gap between signs of life is a pause
PAUSE_MEMORY_SEC = 10.0   # redelivery of queued messages can take seconds

_handling = threading.local()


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
            # Not Event.wait(): depending on how Python was built, its timeout
            # can be a wall-clock deadline. time.sleep() is never one.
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


def sent_at(default: float) -> float:
    """Monotonic time at which the message being handled was sent.

    Differs from ``default``, the caller's reading of the time, only for
    messages sent while this process was paused, and only under spin().
    """
    sent = getattr(_handling, 'sent', None)
    return default if sent is None else min(default, sent)


class _PauseAwareExecutor(SingleThreadedExecutor):
    """Notices that the process did not run, before any queued work is handled."""

    def __init__(self, node, timeout_sec: float) -> None:
        super().__init__(context=node.context)
        self._node = node
        self._timeout = timeout_sec
        self._faults = node.create_publisher(FaultEvent, '/helix/faults', 10)
        self._lock = threading.Lock()
        self._alive_at = time.monotonic()
        # (begin, end) of recent pauses. All count, not only the last: messages
        # from before a long one can still arrive after a short one.
        self._pauses: List[Tuple[float, float]] = []
        self._unreported: List[float] = []
        self._offsets = {}
        self.watch = SteadyThread(ALIVE_PERIOD_SEC, self._note_alive)

    def _note_alive(self) -> None:
        with self._lock:
            now = time.monotonic()
            if now - self._alive_at > PAUSE_SEC:
                self._pauses.append((self._alive_at, now))
                self._unreported.append(now - self._alive_at)
            self._alive_at = now
            self._pauses = [p for p in self._pauses if now - p[1] <= PAUSE_MEMORY_SEC]

    def _handle_pause(self) -> None:
        self._note_alive()
        with self._lock:
            unreported, self._unreported = self._unreported, []
        if not unreported:
            return
        seconds = max(unreported)
        resumed = getattr(self._node, 'on_resumed', None)
        if resumed is not None:
            resumed(seconds)
        if seconds > self._timeout:
            self._node.get_logger().error(
                f'This node did not run for {seconds:.1f}s, longer than its timeout of '
                f'{self._timeout:.1f}s. It missed what happened meanwhile.')
            self._faults.publish(FaultEvent(
                node_name=self._node.get_name(), fault_type='NETWORK', severity=2,
                detail=f'{self._node.get_name()} did not run for {seconds:.1f}s',
                timestamp=time.time(),
                context_keys=['violation_type', 'seconds'],
                context_values=['not_running', f'{seconds:.3f}']))

    def _sent(self, sub, info) -> Optional[float]:
        """The middleware's send time, moved to the monotonic clock.

        It is wall time, perhaps another computer's. The offset seen on the
        last message before the pause removes a constant difference, and the
        result is kept within the pause, so that no clock can do more harm.
        """
        stamp = info.get('source_timestamp', 0)
        if not stamp:
            return None
        now, offset = time.monotonic(), time.time() - stamp / 1e9
        with self._lock:
            begin = min((p[0] for p in self._pauses), default=None)
        if begin is None:
            self._offsets[sub] = offset
            return None
        age = offset - self._offsets.get(sub, 0.0)
        return max(begin, now - max(0.0, age))

    # rclpy (Humble) takes the message info but does not pass it on.
    def _take_subscription(self, sub):
        with sub.handle:
            return sub.handle.take_message(sub.msg_type, sub.raw)

    async def _execute_subscription(self, sub, taken):
        if taken:
            self._handle_pause()
            _handling.sent = self._sent(sub, taken[1])
            try:
                await await_or_execute(sub.callback, taken[0])
            finally:
                _handling.sent = None

    async def _execute_timer(self, tmr, arg):
        self._handle_pause()
        await super()._execute_timer(tmr, arg)

    async def _execute_guard_condition(self, gc, arg):
        self._handle_pause()
        await super()._execute_guard_condition(gc, arg)


def spin(node, timeout_sec: float) -> None:
    """rclpy.spin() for a node that judges how old something is.

    After a pause, node.on_resumed(seconds) is called first, if it exists. A
    pause longer than ``timeout_sec``, the node's shortest timeout, is an
    error-level fault.
    """
    executor = _PauseAwareExecutor(node, timeout_sec)
    executor.add_node(node)
    try:
        while executor.context.ok():
            executor.spin_once()
    finally:
        executor.watch.stop()
        executor.remove_node(node)
