"""
AnomalyDetector, HELIX Phase 1 fault sensing node.

Subscribes to /diagnostics (DiagnosticArray) and /helix/metrics (Float64MultiArray).
Maintains a rolling window of `window_size` samples per metric.
Emits ANOMALY FaultEvent when Z-score exceeds `zscore_threshold` for
`consecutive_trigger` consecutive samples.
"""
import math
import threading
import time
from collections import deque
from typing import Deque, Dict

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from std_msgs.msg import Float64MultiArray

from helix_core.heartbeat import Heartbeat
from helix_core.timebase import SETTLE_SEC, spin
from helix_msgs.msg import FaultEvent

# ── Constants ────────────────────────────────────────────────────────────────
DEFAULT_ZSCORE_THRESHOLD: float = 3.0
DEFAULT_CONSECUTIVE_TRIGGER: int = 3
DEFAULT_WINDOW_SIZE: int = 60
DEFAULT_MIN_ANOMALY_DURATION_S: float = 2.0
DEFAULT_EMIT_COOLDOWN_S: float = 1.0
FLAT_SIGNAL_EPSILON: float = 1e-6
# After a pause, an anomaly does not span a longer gap between samples than this.
MAX_SAMPLE_GAP_S: float = 1.0


class AnomalyDetector(LifecycleNode):
    """Lifecycle node that detects statistical anomalies in numeric metrics."""

    def __init__(self) -> None:
        """Initialize node and declare parameters."""
        super().__init__("helix_anomaly_detector")
        self._heartbeat = Heartbeat(self)

        self.declare_parameter("zscore_threshold", DEFAULT_ZSCORE_THRESHOLD)
        self.declare_parameter("consecutive_trigger", DEFAULT_CONSECUTIVE_TRIGGER)
        self.declare_parameter("window_size", DEFAULT_WINDOW_SIZE)
        self.declare_parameter("emit_cooldown_s", DEFAULT_EMIT_COOLDOWN_S)
        self.declare_parameter(
            "min_anomaly_duration_s", DEFAULT_MIN_ANOMALY_DURATION_S
        )

        # metric_name -> deque of float samples
        self._windows: Dict[str, Deque[float]] = {}
        # metric_name -> consecutive violation count
        self._consecutive: Dict[str, int] = {}
        # metric_name -> monotonic time when anomaly streak started (None = not active)
        self._anomaly_start: Dict[str, float] = {}
        # metric_name -> monotonic time of the last emitted FaultEvent
        self._last_emit: Dict[str, float] = {}
        # After this process was frozen: monotonic time until which samples may
        # be old ones, and the time of the last sample per metric.
        self._settled_at = 0.0
        self._last_sample: Dict[str, float] = {}
        self._data_lock: threading.Lock = threading.Lock()

        self._fault_pub = None
        self._diagnostics_sub = None
        self._metrics_sub = None

    # ── Lifecycle callbacks ──────────────────────────────────────────────────

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        """Read parameters, create publishers/subscribers."""
        self._zscore_threshold = self.get_parameter("zscore_threshold").value
        self._consecutive_trigger = self.get_parameter("consecutive_trigger").value
        self._window_size = self.get_parameter("window_size").value
        self._emit_cooldown_s = self.get_parameter("emit_cooldown_s").value
        self._min_anomaly_duration_s = self.get_parameter(
            "min_anomaly_duration_s"
        ).value

        # deque(maxlen=0) silently never fills, so a non-positive window_size
        # would leave the detector permanently blind instead of failing. The
        # C++ port already refused to configure here; both sides now do.
        if self._window_size <= 0:
            self.get_logger().error(
                f"window_size must be > 0 (got {self._window_size}); "
                "refusing to configure"
            )
            return TransitionCallbackReturn.FAILURE

        self._fault_pub = self.create_publisher(FaultEvent, "/helix/faults", 10)
        self._diagnostics_sub = self.create_subscription(
            DiagnosticArray, "/diagnostics", self._on_diagnostics, 10
        )
        self._metrics_sub = self.create_subscription(
            Float64MultiArray, "/helix/metrics", self._on_metric, 100
        )
        self.get_logger().info(
            f"AnomalyDetector configured, zscore_threshold={self._zscore_threshold} "
            f"consecutive_trigger={self._consecutive_trigger} "
            f"window_size={self._window_size} "
            f"emit_cooldown_s={self._emit_cooldown_s} "
            f"min_anomaly_duration_s={self._min_anomaly_duration_s}"
        )
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        """Activate the anomaly detector."""
        self._heartbeat.start()
        self.get_logger().info("AnomalyDetector activated.")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        """Deactivate the anomaly detector."""
        self._heartbeat.stop()
        self.get_logger().info("AnomalyDetector deactivated.")
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        """Destroy publishers/subscribers and clear data."""
        if self._fault_pub:
            self.destroy_publisher(self._fault_pub)
        if self._diagnostics_sub:
            self.destroy_subscription(self._diagnostics_sub)
        if self._metrics_sub:
            self.destroy_subscription(self._metrics_sub)
        with self._data_lock:
            self._windows.clear()
            self._consecutive.clear()
            self._anomaly_start.clear()
            self._last_emit.clear()
        return TransitionCallbackReturn.SUCCESS

    def on_resumed(self, seconds: float) -> None:
        """Called before queued messages when this process had been frozen.

        Time in which no sample could be seen does not make an anomaly longer.
        """
        with self._data_lock:
            now = time.monotonic()
            self._settled_at = now + SETTLE_SEC
            # Not cleared: the wait for a late first sample is a gap as well.
            self._last_sample = dict.fromkeys(self._windows, now)
            for metric_name in self._anomaly_start:
                self._anomaly_start[metric_name] += seconds

    # ── Callbacks ────────────────────────────────────────────────────────────

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        """Extract numeric values from DiagnosticArray and run anomaly check."""
        for status in msg.status:
            for kv in status.values:
                try:
                    value = float(kv.value)
                except ValueError:
                    continue
                metric_name = f"{status.name}/{kv.key}"
                self._process_sample(metric_name, value)

    def _on_metric(self, msg: Float64MultiArray) -> None:
        """Process a metric from /helix/metrics; label comes from layout.dim[0].label."""
        if not msg.layout.dim:
            self.get_logger().warn(
                "Received Float64MultiArray with no dim labels, skipping"
            )
            return
        metric_name = msg.layout.dim[0].label
        if not metric_name:
            return
        for value in msg.data:
            self._process_sample(metric_name, value)

    def _process_sample(self, metric_name: str, value: float) -> None:
        """
        Compute Z-score against the existing window, then append new sample.

        Z-score is evaluated BEFORE appending so that anomalous values do not
        immediately contaminate the baseline statistics. This ensures consecutive
        violations remain detectable even when multiple spikes occur in sequence.

        NaN handling: topic_rate_monitor emits NaN when a watched topic has
        gone silent for the full rolling window (see rate_window.rate_or_nan).
        Z-score arithmetic on NaN produces NaN, which fails every threshold
        comparison, so without this branch a silent topic would produce zero
        anomalies. Treat NaN as a violation of the same shape as a z-score
        breach so that the existing consecutive_trigger + R1 path still fires.
        """
        now = time.monotonic()

        with self._data_lock:
            if metric_name not in self._windows:
                self._windows[metric_name] = deque(maxlen=self._window_size)
                self._consecutive[metric_name] = 0
            window = self._windows[metric_name]
            if now < self._settled_at:
                if now - self._last_sample.get(metric_name, now) > MAX_SAMPLE_GAP_S:
                    self._anomaly_start.pop(metric_name, None)
                self._last_sample[metric_name] = now

            if math.isnan(value):
                # Stale topic, don't pollute the window with NaN (would
                # poison all future z-scores) but count it as a violation.
                self._consecutive[metric_name] += 1
                consecutive = self._consecutive[metric_name]

                # Track duration: record when the anomaly streak started.
                if metric_name not in self._anomaly_start:
                    self._anomaly_start[metric_name] = now

                self.get_logger().warn(
                    f"Metric '{metric_name}' stale (NaN), "
                    f"consecutive violation #{consecutive}"
                )
                if consecutive >= self._consecutive_trigger:
                    elapsed = now - self._anomaly_start[metric_name]
                    if (
                        self._min_anomaly_duration_s <= 0.0
                        or elapsed >= self._min_anomaly_duration_s
                    ):
                        if self._cooldown_expired(metric_name, now):
                            self._last_emit[metric_name] = now
                            self._emit_stale_fault(metric_name, consecutive)
                        else:
                            self.get_logger().debug(
                                f"Metric '{metric_name}' stale ANOMALY suppressed "
                                f"by emit_cooldown_s={self._emit_cooldown_s}"
                            )
                    else:
                        self.get_logger().debug(
                            f"Metric '{metric_name}' stale ANOMALY suppressed by "
                            f"min_anomaly_duration_s={self._min_anomaly_duration_s} "
                            f"(elapsed={elapsed:.3f}s)"
                        )
                return

            if len(window) >= 2:
                # Compute mean/std from historical samples (before this new value)
                samples = list(window)
                mean = sum(samples) / len(samples)
                variance = sum((s - mean) ** 2 for s in samples) / len(samples)
                std = math.sqrt(variance)

                if std < FLAT_SIGNAL_EPSILON:
                    self.get_logger().debug(
                        f"Metric '{metric_name}' is flat (std={std:.2e}), skipping Z-score"
                    )
                else:
                    zscore = abs((value - mean) / std)

                    if zscore > self._zscore_threshold:
                        self._consecutive[metric_name] += 1
                        consecutive = self._consecutive[metric_name]

                        # Track duration: record when the anomaly streak started.
                        if metric_name not in self._anomaly_start:
                            self._anomaly_start[metric_name] = now

                        self.get_logger().warn(
                            f"Metric '{metric_name}' Z-score={zscore:.2f} "
                            f"(consecutive violation #{consecutive})"
                        )

                        if consecutive >= self._consecutive_trigger:
                            elapsed = now - self._anomaly_start[metric_name]
                            if (
                                self._min_anomaly_duration_s <= 0.0
                                or elapsed >= self._min_anomaly_duration_s
                            ):
                                if self._cooldown_expired(metric_name, now):
                                    self._last_emit[metric_name] = now
                                    self._emit_anomaly_fault(
                                        metric_name, value, mean, std, zscore,
                                        consecutive,
                                    )
                                else:
                                    self.get_logger().debug(
                                        f"Metric '{metric_name}' ANOMALY suppressed "
                                        f"by emit_cooldown_s="
                                        f"{self._emit_cooldown_s}"
                                    )
                            else:
                                self.get_logger().debug(
                                    f"Metric '{metric_name}' ANOMALY suppressed by "
                                    f"min_anomaly_duration_s="
                                    f"{self._min_anomaly_duration_s} "
                                    f"(elapsed={elapsed:.3f}s)"
                                )
                    else:
                        if self._consecutive[metric_name] > 0:
                            self.get_logger().debug(
                                f"Metric '{metric_name}' Z-score dropped to {zscore:.2f}, "
                                "resetting consecutive counter"
                            )
                        self._consecutive[metric_name] = 0
                        # Reset duration tracker when metric returns to normal.
                        self._anomaly_start.pop(metric_name, None)

            # Always append after evaluating, keeps baseline from being poisoned
            window.append(value)

    def _cooldown_expired(self, metric_name: str, now: float) -> bool:
        """True when this metric may emit again.

        emit_cooldown_s <= 0.0 means legacy flood behavior: emit on every
        sample once the trigger streak is reached. Otherwise a metric emits
        at most once per emit_cooldown_s. ``now`` is monotonic, as in the C++
        port: on the wall clock, a step back mutes the metric until the clock
        catches up.

        Caller must hold self._data_lock.
        """
        if self._emit_cooldown_s <= 0.0:
            return True
        last = self._last_emit.get(metric_name)
        if last is None:
            return True
        return (now - last) >= self._emit_cooldown_s

    def _emit_anomaly_fault(
        self,
        metric_name: str,
        value: float,
        mean: float,
        std: float,
        zscore: float,
        consecutive: int,
    ) -> None:
        """Build and publish an ANOMALY FaultEvent."""
        msg = FaultEvent()
        msg.node_name = metric_name  # spec: use metric_name as identifier for ANOMALY
        msg.fault_type = "ANOMALY"
        msg.severity = 2
        msg.detail = (
            f"Metric '{metric_name}' Z-score {zscore:.2f} exceeded threshold "
            f"on {self._consecutive_trigger} consecutive samples"
        )
        msg.timestamp = time.time()
        msg.context_keys = [
            "metric_name", "current_value", "window_mean",
            "window_std", "zscore", "consecutive_count",
        ]
        msg.context_values = [
            metric_name,
            str(round(value, 4)),
            str(round(mean, 4)),
            str(round(std, 6)),
            str(round(zscore, 2)),
            str(consecutive),
        ]
        self._fault_pub.publish(msg)
        self.get_logger().info(
            f"FaultEvent emitted: ANOMALY for '{metric_name}' "
            f"(zscore={zscore:.2f}, consecutive={consecutive})"
        )

    def _emit_stale_fault(self, metric_name: str, consecutive: int) -> None:
        """Build and publish an ANOMALY FaultEvent for a stale (NaN) metric.

        Same fault_type ('ANOMALY') as the z-score path so R1 in
        helix_diagnosis catches both without a new rule; downstream consumers
        can disambiguate via context_keys['violation_type'] == 'stale'.
        """
        msg = FaultEvent()
        msg.node_name = metric_name
        msg.fault_type = "ANOMALY"
        msg.severity = 2
        msg.detail = (
            f"Metric '{metric_name}' stale, no samples in window "
            f"on {consecutive} consecutive checks"
        )
        msg.timestamp = time.time()
        msg.context_keys = [
            "metric_name", "violation_type", "consecutive_count",
        ]
        msg.context_values = [
            metric_name,
            "stale",
            str(consecutive),
        ]
        self._fault_pub.publish(msg)
        self.get_logger().info(
            f"FaultEvent emitted: ANOMALY (stale) for '{metric_name}' "
            f"consecutive={consecutive}"
        )


def main(args=None) -> None:
    """Entry point for helix_anomaly_detector console script."""
    rclpy.init(args=args)
    node = AnomalyDetector()
    try:
        spin(node, DEFAULT_MIN_ANOMALY_DURATION_S)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # try_shutdown is a no-op if rclpy's signal handler already shut the
        # context down (the common path under `ros2 launch` SIGINT). Plain
        # rclpy.shutdown() raises RCLError("rcl_shutdown already called") here.
        rclpy.try_shutdown()
