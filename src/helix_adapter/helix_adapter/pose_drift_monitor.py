"""PoseDriftMonitor, HELIX adapter lifecycle node.

Subscribes to a ``geometry_msgs/PoseStamped`` topic, tracks 3D displacement
between consecutive poses, and publishes the instantaneous displacement rate
(m/s) as a labeled metric on ``/helix/metrics``. Stale (no pose update within
``stale_sec``) emits NaN.

Parameters:
    topic (str, default /utlidar/robot_pose)
    stale_sec (float, default 5.0): NaN-threshold for no-update staleness.
    min_dt (float, default 1e-3): drop updates closer than this in time.
    publish_period_sec (float, default 0.5)
    metric_name (str, default pose/displacement_rate_m_s)
"""
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from helix_core.heartbeat import Heartbeat
from helix_core.timebase import SETTLE_SEC, create_elapsed_timer, spin, stop_timer
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from std_msgs.msg import Float64MultiArray

from helix_adapter._metrics import make_metric
from helix_adapter.pose_drift import DisplacementTracker

DEFAULT_STALE_SEC = 5.0


class PoseDriftMonitor(LifecycleNode):
    def __init__(self) -> None:
        super().__init__("helix_pose_drift_monitor")
        self._heartbeat = Heartbeat(self)
        self.declare_parameter("topic", "/utlidar/robot_pose")
        self.declare_parameter("stale_sec", DEFAULT_STALE_SEC)
        self.declare_parameter("min_dt", 1e-3)
        self.declare_parameter("publish_period_sec", 0.5)
        self.declare_parameter("metric_name", "pose/displacement_rate_m_s")

        self._tracker = None
        self._settled_at = 0.0   # monotonic; before it, a pose may be an old one
        self._last_arrival = None
        self._sub = None
        self._metrics_pub = None
        self._timer = None

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        self._stale_sec = float(self.get_parameter("stale_sec").value)
        self._tracker = self._new_tracker()
        topic = str(self.get_parameter("topic").value)
        self._sub = self.create_subscription(
            PoseStamped, topic, self._on_pose, 10
        )
        self._metrics_pub = self.create_publisher(
            Float64MultiArray, "/helix/metrics", 10
        )
        self.get_logger().info(
            f"PoseDriftMonitor configured, topic={topic}"
        )
        return TransitionCallbackReturn.SUCCESS

    def _new_tracker(self) -> DisplacementTracker:
        return DisplacementTracker(
            stale_sec=self._stale_sec, min_dt=float(self.get_parameter("min_dt").value))

    def on_resumed(self, seconds: float) -> None:
        """Called before queued messages when this process had been frozen.

        Queued poses arrive microseconds apart and would look like a jump. As in
        TopicRateMonitor, relearn after the queue is drained; silence still counts.
        """
        now = time.monotonic()
        self._settled_at = now + SETTLE_SEC
        if self._tracker is not None:
            self._tracker = self._new_tracker()
        if self._last_arrival is not None:
            self._last_arrival = min(now, self._last_arrival + seconds)

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self._heartbeat.start()
        period = float(self.get_parameter("publish_period_sec").value)
        self._timer = create_elapsed_timer(self, period, self._publish)
        self.get_logger().info("PoseDriftMonitor activated.")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self._heartbeat.stop()
        if self._timer is not None:
            stop_timer(self, self._timer)
            self._timer = None
        self.get_logger().info("PoseDriftMonitor deactivated.")
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        if self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None
        if self._metrics_pub is not None:
            self.destroy_publisher(self._metrics_pub)
            self._metrics_pub = None
        self._tracker = None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        return self.on_cleanup(state)

    def _on_pose(self, msg: PoseStamped) -> None:
        if self._tracker is None:
            return
        now = self._last_arrival = time.monotonic()
        if now < self._settled_at:
            return
        p = msg.pose.position
        self._tracker.update(p.x, p.y, p.z, t=now)

    def _publish(self) -> None:
        if self._metrics_pub is None or self._tracker is None:
            return
        now = time.monotonic()
        rate = self._tracker.rate_or_nan(now)
        if now < self._settled_at + 0.5:   # time for two poses at 4 Hz or more
            silent = now - self._last_arrival if self._last_arrival is not None else math.inf
            if silent < self._stale_sec:
                return   # not known after a pause
            rate = math.nan
        name = str(self.get_parameter("metric_name").value)
        self._metrics_pub.publish(make_metric(name, rate))


def main(args=None):
    rclpy.init(args=args)
    node = PoseDriftMonitor()
    try:
        spin(node, DEFAULT_STALE_SEC)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
