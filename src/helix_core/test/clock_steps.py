"""Simulated clocks for the wall-clock step tests.

``SteppedTime`` stands in for the ``time`` module inside a node's module. The
monotonic clock only ever advances; the wall clock follows it plus an offset
that a step profile changes, which is what NTP, a dead RTC battery or an
operator running ``date -s`` does to a real robot.
"""
WALL_EPOCH = 1_790_000_000.0
HOUR = 3600.0


class SteppedTime:
    """Drop-in for the ``time`` module: ``time()`` can step, ``monotonic()`` cannot."""

    def __init__(self, steps=(), start=100.0):
        # steps: iterable of (seconds since start, new wall offset in seconds)
        self._steps = sorted(steps)
        self._start = start
        self._mono = start

    @property
    def t(self) -> float:
        """Seconds since the start of the scenario."""
        return self._mono - self._start

    def advance(self, dt: float) -> None:
        self._mono += dt

    def monotonic(self) -> float:
        return self._mono

    def time(self) -> float:
        return self.wall_at(self.t)

    def wall_at(self, t: float) -> float:
        """Wall time shown at scenario time ``t``."""
        offset = 0.0
        for at, value in self._steps:
            if t >= at:
                offset = value
        return WALL_EPOCH + self._start + t + offset


class Recorder:
    """Publisher stand-in that keeps every message with its scenario time."""

    def __init__(self, clock):
        self._clock = clock
        self.sent = []

    def publish(self, msg):
        self.sent.append((self._clock.t, msg))

    @property
    def times(self):
        return [t for t, _ in self.sent]
