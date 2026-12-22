"""TopicRateMonitor, HELIX adapter lifecycle node.

Subscribes to configured topics, tracks callback-arrival rate per topic over
a rolling window, and publishes each topic's Hz as a labeled scalar metric on
``/helix/metrics``. Stale topics (no message in window) emit NaN so downstream
consumers can distinguish "no data" from "0 Hz".

Parameters:
    window_sec (float, default 5.0): rolling window for rate estimation.
    publish_period_sec (float, default 0.5): metric publish cadence.
    topics (list[str], default GO2 defaults): topics to subscribe to.
    sim_mode (bool, default False): if true, remap /utlidar/cloud to
        /utlidar/cloud_throttled for Isaac Sim fault-injection harness.
"""
import math
import time
from typing import Optional

import rclpy
from geometry_msgs.msg import PoseStamped
from helix_core.heartbeat import Heartbeat
from helix_core.timebase import SETTLE_SEC, create_elapsed_timer, spin, stop_timer
from nav_msgs.msg import Odometry
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import Float64MultiArray, String

from helix_adapter._metrics import make_metric
from helix_adapter.rate_window import RateWindow

# Default topic set for the GO2: rates confirmed from hardware_eval bag captures.
_DEFAULT_TOPICS = [
    "/utlidar/imu",
    "/utlidar/robot_odom",
    "/utlidar/robot_pose",
    "/utlidar/cloud",
    "/gnss",
    "/multiplestate",
]

DEFAULT_WINDOW_SEC = 5.0

# ROS message type registry, kept small & explicit so failing imports surface
# at configure time, not later as KeyError in a callback.
_TYPE_MAP = {
    "/utlidar/imu": Imu,
    "/utlidar/robot_odom": Odometry,
    "/utlidar/robot_pose": PoseStamped,
    "/utlidar/cloud": PointCloud2,
    "/utlidar/cloud_throttled": PointCloud2,
    "/gnss": String,
    "/multiplestate": String,
}

# Sensor topics use best-effort QoS on the GO2.
_BEST_EFFORT_TYPES = {Imu, PointCloud2}


class TopicRateMonitor(LifecycleNode):
    def __init__(self) -> None:
        super().__init__("helix_topic_rate_monitor")
        self._heartbeat = Heartbeat(self)
        self.declare_parameter("window_sec", DEFAULT_WINDOW_SEC)
        self.declare_parameter("publish_period_sec", 0.5)
        self.declare_parameter("topics", _DEFAULT_TOPICS)
        self.declare_parameter("sim_mode", False)

        self._windows: dict = {}
        # After this process was frozen (monotonic): arrivals before _settled_at
        # may be old ones, and no rate is known until _known_at.
        self._settled_at = self._known_at = 0.0
        self._last_arrival: dict = {}
        self._subs: list = []
        self._metrics_pub = None
        self._timer = None

    def _resolve_topics(self) -> list:
        topics = list(self.get_parameter("topics").value)
        if self.get_parameter("sim_mode").value:
            topics = [
                "/utlidar/cloud_throttled" if t == "/utlidar/cloud" else t
                for t in topics
            ]
        return topics

    def _qos_for(self, msg_type) -> int:
        if msg_type in _BEST_EFFORT_TYPES:
            return QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
        return 10

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        window_sec = float(self.get_parameter("window_sec").value)
        self._window_sec = window_sec
        topics = self._resolve_topics()

        for topic in topics:
            if topic not in _TYPE_MAP:
                self.get_logger().error(
                    f"Unknown topic type for {topic!r}; skipping")
                continue
            self._windows[topic] = RateWindow(window_sec=window_sec)
            msg_type = _TYPE_MAP[topic]
            sub = self.create_subscription(
                msg_type, topic,
                lambda _msg, t=topic: self._on_message(t),
                self._qos_for(msg_type),
            )
            self._subs.append(sub)

        self._metrics_pub = self.create_publisher(
            Float64MultiArray, "/helix/metrics", 10)

        self.get_logger().info(
            f"TopicRateMonitor configured, {len(self._windows)} topics, "
            f"window={window_sec}s"
        )
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self._heartbeat.start()
        period = float(self.get_parameter("publish_period_sec").value)
        self._timer = create_elapsed_timer(self, period, self._publish)
        self.get_logger().info("TopicRateMonitor activated.")
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self._heartbeat.stop()
        if self._timer is not None:
            stop_timer(self, self._timer)
            self._timer = None
        self.get_logger().info("TopicRateMonitor deactivated.")
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        for sub in self._subs:
            self.destroy_subscription(sub)
        self._subs.clear()
        self._windows.clear()
        self._last_arrival.clear()
        if self._metrics_pub is not None:
            self.destroy_publisher(self._metrics_pub)
            self._metrics_pub = None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        return self.on_cleanup(state)

    def on_resumed(self, seconds: float) -> None:
        """Called before queued messages when this process had been frozen.

        Arrival times are wrong until the queue is drained, so relearn the rates
        from a full window after that. Silence is still told: it is counted in
        time that this process ran, and any arrival ends it.
        """
        now = time.monotonic()
        self._settled_at = now + SETTLE_SEC
        self._known_at = self._settled_at + self._window_sec
        for topic, window in self._windows.items():
            window.clear()
            if topic in self._last_arrival:
                self._last_arrival[topic] = min(now, self._last_arrival[topic] + seconds)

    def _on_message(self, topic: str) -> None:
        now = self._last_arrival[topic] = time.monotonic()
        if now >= self._settled_at:
            self._windows[topic].record()

    def _rate(self, topic: str) -> Optional[float]:
        """Hz, NaN if silent for the window, or None if not known after a pause."""
        now = time.monotonic()
        if now >= self._known_at:
            return self._windows[topic].rate_or_nan()
        silent = now - self._last_arrival.get(topic, -math.inf)
        return math.nan if silent > self._window_sec else None

    def _publish(self) -> None:
        if self._metrics_pub is None:
            return
        for topic in self._windows:
            rate = self._rate(topic)
            if rate is None:
                continue
            clean = topic.replace("/", "_").lstrip("_")
            self._metrics_pub.publish(make_metric(f"rate_hz/{clean}", rate))


def main(args=None):
    rclpy.init(args=args)
    node = TopicRateMonitor()
    try:
        spin(node, DEFAULT_WINDOW_SEC)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
