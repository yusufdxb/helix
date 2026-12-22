"""
RecoveryNode lifecycle node.

The only node in HELIX that publishes actuation commands.
All safety checks live here: enable flag, per-fault cooldown, action allowlist.
If this node dies, twist_mux drops its input and passes on nav's commands again.

While a stop is held, a thread of this node publishes the zero velocity. It
depends on neither the executor nor /clock, both of which can stall. The
executor in turn watches that thread: if it stops working, this node raises a
fault and stops its heartbeat.
"""
import time
from dataclasses import dataclass
from typing import Dict, Optional

import rclpy
from geometry_msgs.msg import Twist
from helix_core.heartbeat import Heartbeat
from helix_core.timebase import SETTLE_SEC, SteadyThread, SteadyTimer, spin
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn

from helix_msgs.msg import FaultEvent, RecoveryAction, RecoveryHint

ACTION_STOP = 'STOP_AND_HOLD'
ACTION_RESUME = 'RESUME'
ACTION_LOG_ONLY = 'LOG_ONLY'

ALLOWED_ACTIONS = {ACTION_STOP, ACTION_RESUME, ACTION_LOG_ONLY}

# LOG_ONLY is allowlisted but never actuates.
PUBLISHING_ACTIONS = {ACTION_STOP, ACTION_RESUME}

PUBLISH_HZ: float = 20.0
WATCH_HZ: float = 10.0
# twist_mux drops an input after 0.5 s, so a longer gap ends the stop.
STOP_THREAD_TIMEOUT_SEC: float = 0.5
FAULT_REPEAT_SEC: float = 5.0
ZERO_TOLERANCE: float = 1e-4


def is_zero(twist: Twist) -> bool:
    return all(abs(v) <= ZERO_TOLERANCE for v in (
        twist.linear.x, twist.linear.y, twist.linear.z,
        twist.angular.x, twist.angular.y, twist.angular.z))


class MuxWatch:
    """Decides whether a held stop reaches the mux output. No ROS; times are passed in."""

    def __init__(self, timeout_sec: float):
        self._timeout = timeout_sec
        self._last_zero: Optional[float] = None
        self._last_other: Optional[float] = None
        self._last_report: Optional[float] = None

    def on_output(self, zero: bool, now: float) -> None:
        if zero:
            self._last_zero = now
        else:
            self._last_other = now

    def check(self, hold_since: Optional[float], now: float) -> Optional[str]:
        """Return a fault description when one is due, else None."""
        if hold_since is None:
            self._last_report = None
            return None
        seen = max(hold_since, self._last_zero or 0.0)
        missing = now - seen
        if missing <= self._timeout:
            self._last_report = None
            return None
        if self._last_report is not None and now - self._last_report < FAULT_REPEAT_SEC:
            return None
        self._last_report = now
        overridden = self._last_other is not None and now - self._last_other <= self._timeout
        state = 'carries non-zero commands' if overridden else 'is silent'
        return f'no zero velocity for {missing:.1f}s while holding; the output {state}'


@dataclass
class EnvelopeResult:
    status: str          # 'ACCEPTED' | 'SUPPRESSED_*'
    publish: bool        # whether to actuate
    reason: str


class SafetyEnvelope:
    """Pure and unit-testable without ROS 2."""

    def __init__(self, enabled: bool, cooldown_seconds: float,
                 allowed_actions=None):
        self.enabled = enabled
        self.cooldown_seconds = cooldown_seconds
        self.allowed_actions = set(
            ALLOWED_ACTIONS if allowed_actions is None else allowed_actions
        )
        self._last_action_time: Dict[str, float] = {}

    def evaluate(self, action: str, fault_type: str, now: float,
                 settling: bool = False) -> EnvelopeResult:
        """``settling``: this node was frozen, so hints may be old and bunched up."""
        if not self.enabled:
            return EnvelopeResult('SUPPRESSED_DISABLED', False, 'recovery.enabled is false')
        if action not in self.allowed_actions:
            return EnvelopeResult('SUPPRESSED_ALLOWLIST', False, f'{action} not in allowlist')
        # RESUME ends a STOP_AND_HOLD. It must never be rate-limited by the
        # cooldown of the stop it is clearing, or a safety stop could suppress
        # its own release and hold the robot longer than the fault lasts.
        # Cooldown exists only to damp STOP_AND_HOLD flapping.
        if action != ACTION_RESUME:
            last = self._last_action_time.get(fault_type)
            # Bunched-up stops say nothing about flapping, and none may be lost.
            if (not settling and last is not None
                    and (now - last) < self.cooldown_seconds):
                return EnvelopeResult('SUPPRESSED_COOLDOWN', False,
                                      f'cooldown active for {fault_type} ({now - last:.2f}s)')
            self._last_action_time[fault_type] = now
        elif settling:
            return EnvelopeResult('DEFERRED_AFTER_PAUSE', False,
                                  'this node was frozen; released later unless a stop arrives')
        publish = action in PUBLISHING_ACTIONS
        return EnvelopeResult('ACCEPTED', publish, f'action {action} accepted')


class RecoveryNode(LifecycleNode):

    def __init__(self):
        super().__init__('helix_recovery_node')
        self._heartbeat = Heartbeat(self)
        self.declare_parameter('enabled', False)
        self.declare_parameter('cooldown_seconds', 5.0)
        self.declare_parameter('allowed_actions', sorted(ALLOWED_ACTIONS))
        # Output of the velocity mux. While holding, a fault is raised if no
        # zero appears there within the timeout. Empty: no mux, no check.
        self.declare_parameter('mux_output_topic', '')
        self.declare_parameter('mux_output_timeout_seconds', 0.5)

        self._envelope: Optional[SafetyEnvelope] = None
        self._sub = None
        self._pub_cmd = None
        self._pub_audit = None
        self._pub_fault = None
        self._mux_sub = None
        self._mux_watch: Optional[MuxWatch] = None
        self._stop_thread: Optional[SteadyThread] = None
        self._watch_timer: Optional[SteadyTimer] = None
        # Written by the stop thread, read by the watch timer.
        self._stop_thread_ok_at: float = 0.0           # monotonic
        self._stop_thread_error: Optional[str] = None
        self._stop_thread_reported_at: Optional[float] = None

        # Recovery state
        self._current_action: Optional[str] = None     # ACTION_STOP when holding; None when idle
        self._hold_since: Optional[float] = None       # monotonic; None when idle
        self._last_fault_type: Optional[str] = None

        # After this process was frozen. The order of hints is known, their age
        # is not: a stop counts at once, a RESUME only when none followed it by
        # _settled_at (monotonic).
        self._settled_at: float = 0.0
        self._deferred_resume: Optional[RecoveryHint] = None

    def on_configure(self, state: State) -> TransitionCallbackReturn:
        enabled = self.get_parameter('enabled').value
        cooldown = self.get_parameter('cooldown_seconds').value
        allowed_actions = set(self.get_parameter('allowed_actions').value)
        unsupported = allowed_actions - ALLOWED_ACTIONS
        if unsupported:
            self.get_logger().error(
                f'allowed_actions contains unsupported values: {sorted(unsupported)}'
            )
            return TransitionCallbackReturn.FAILURE
        self._envelope = SafetyEnvelope(
            enabled=enabled,
            cooldown_seconds=cooldown,
            allowed_actions=allowed_actions,
        )
        self._pub_cmd = self.create_lifecycle_publisher(Twist, '/helix/cmd_vel', 10)
        self._pub_audit = self.create_lifecycle_publisher(RecoveryAction, '/helix/recovery_actions', 10)
        self._pub_fault = self.create_publisher(FaultEvent, '/helix/faults', 10)
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self._heartbeat.start()
        self._sub = self.create_subscription(RecoveryHint, '/helix/recovery_hints', self._on_hint, 10)
        topic = self.get_parameter('mux_output_topic').value
        if topic:
            self._mux_watch = MuxWatch(self.get_parameter('mux_output_timeout_seconds').value)
            self._mux_sub = self.create_subscription(Twist, topic, self._on_mux_output, 10)
        if self.get_clock().ros_time_is_active:
            self.get_logger().warn(
                'use_sim_time is set. RECOVER still runs on real time, but DIAGNOSE and '
                'the metric publishers follow /clock: without it no fault is detected and '
                'no hold is released. Do not set use_sim_time on a robot.')
        result = super().on_activate(state)   # activates the publishers first
        self._stop_thread_ok_at = time.monotonic()
        self._stop_thread_error = self._stop_thread_reported_at = None
        # Idle until _current_action is set to STOP.
        self._stop_thread = SteadyThread(
            1.0 / PUBLISH_HZ, self._on_publish_tick, on_error=self._on_publish_error)
        self._watch_timer = SteadyTimer(self, 1.0 / WATCH_HZ, self._on_watch_tick)
        return result

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self._heartbeat.stop()
        if self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None
        self._end_stop_thread()
        if self._mux_sub is not None:
            self.destroy_subscription(self._mux_sub)
            self._mux_sub = self._mux_watch = None
        # Drop any in-progress hold so a later re-activate cannot resurrect a
        # stale STOP with no live fault behind it.
        self._current_action = self._hold_since = self._deferred_resume = None
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        """Destroy publishers created in on_configure; return to unconfigured."""
        self._end_stop_thread()   # still running if shut down while active
        if self._pub_cmd is not None:
            self.destroy_publisher(self._pub_cmd)
            self._pub_cmd = None
        if self._pub_audit is not None:
            self.destroy_publisher(self._pub_audit)
            self._pub_audit = None
        if self._pub_fault is not None:
            self.destroy_publisher(self._pub_fault)
            self._pub_fault = None
        self._envelope = None
        self._current_action = self._hold_since = self._deferred_resume = None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        """Release resources on shutdown from any lifecycle state."""
        return self.on_cleanup(state)

    def destroy_node(self):
        self._end_stop_thread()
        return super().destroy_node()

    def _end_stop_thread(self) -> None:
        if self._watch_timer is not None:
            self._watch_timer.cancel()
            self._watch_timer = None
        if self._stop_thread is not None:
            self._stop_thread.stop()
            self._stop_thread = None

    def _stamp(self) -> float:
        """ROS time for the audit message; not for measuring durations."""
        return self.get_clock().now().nanoseconds / 1e9

    def _on_hint(self, msg: RecoveryHint) -> None:
        # Cooldown is keyed by fault_type. RecoveryHint carries no fault_type,
        # so rule_matched is the proxy (R1 -> ANOMALY, R3 -> LOG_PATTERN,
        # R4 -> CRASH). R2 emits RESUME, which the envelope exempts from
        # cooldown, so its key is never consulted.
        fault_type = _rule_to_fault_type(msg.rule_matched)
        now = time.monotonic()
        result = self._envelope.evaluate(
            msg.suggested_action, fault_type, now, settling=now < self._settled_at)
        self._audit(msg, result)
        if msg.suggested_action == ACTION_STOP:
            self._deferred_resume = None
        elif result.status == 'DEFERRED_AFTER_PAUSE':
            self._deferred_resume = msg
        if not result.publish:
            return
        if msg.suggested_action == ACTION_STOP:
            if self._hold_since is None:
                self._hold_since = time.monotonic()
            self._current_action = ACTION_STOP
        elif msg.suggested_action == ACTION_RESUME:
            self._current_action = self._hold_since = self._deferred_resume = None

    def _on_publish_tick(self) -> None:
        """Runs on the stop thread, not in the executor."""
        if self._current_action == ACTION_STOP:
            t = Twist()   # zero velocity
            self._pub_cmd.publish(t)
        self._stop_thread_error = None
        self._stop_thread_ok_at = time.monotonic()

    def _on_publish_error(self, exc: Exception) -> None:
        self._stop_thread_error = repr(exc)

    def _on_watch_tick(self) -> None:
        """Runs in the executor, so a stuck stop thread cannot stop the checks."""
        now = time.monotonic()
        if self._deferred_resume is not None and now >= self._settled_at:
            hint, self._deferred_resume = self._deferred_resume, None
            self._on_hint(hint)
        self._check_stop_thread(now)
        if self._mux_watch is not None:
            problem = self._mux_watch.check(self._hold_since, now)
            if problem is not None:
                topic = self.get_parameter('mux_output_topic').value
                self._raise_fault('stop_not_delivered', topic, problem)

    def on_resumed(self, seconds: float) -> None:
        """Called before queued messages when this process had been frozen."""
        now = time.monotonic()
        self._settled_at = now + SETTLE_SEC
        if self._current_action == ACTION_STOP and seconds > STOP_THREAD_TIMEOUT_SEC:
            self._raise_fault(
                'stop_not_published', '/helix/cmd_vel',
                f'no zero velocity for {seconds:.1f}s while holding: this node was frozen')
        self._stop_thread_ok_at = max(self._stop_thread_ok_at, now)

    def _check_stop_thread(self, now: float) -> None:
        """Without a working stop thread this node must not look healthy."""
        silent = now - self._stop_thread_ok_at
        if silent <= STOP_THREAD_TIMEOUT_SEC:
            if self._stop_thread_reported_at is not None:
                self._stop_thread_reported_at = None
                self._heartbeat.start()
                self.get_logger().warn('The stop publisher works again.')
            return
        last = self._stop_thread_reported_at
        if last is not None and now - last < FAULT_REPEAT_SEC:
            return
        self._stop_thread_reported_at = now
        self._heartbeat.stop()
        cause = self._stop_thread_error or 'stuck in publish'
        self._raise_fault(
            'stop_not_published', '/helix/cmd_vel',
            f'the stop publisher has not worked for {silent:.1f}s ({cause})')

    def _on_mux_output(self, msg: Twist) -> None:
        if self._mux_watch is not None:
            self._mux_watch.on_output(is_zero(msg), time.monotonic())

    def _raise_fault(self, violation: str, topic: str, problem: str) -> None:
        msg = FaultEvent()
        msg.node_name = self.get_name()
        # NETWORK, not ANOMALY: DIAGNOSE must not extend or start a hold on this.
        msg.fault_type = 'NETWORK'
        msg.severity = 2
        msg.detail = f'{topic}: {problem}'
        msg.timestamp = time.time()
        msg.context_keys = ['violation_type', 'topic']
        msg.context_values = [violation, topic]
        self._pub_fault.publish(msg)
        self.get_logger().error(f'A stop would not reach the robot. {msg.detail}')

    def _audit(self, hint: RecoveryHint, result: EnvelopeResult) -> None:
        msg = RecoveryAction()
        msg.fault_id = hint.fault_id
        msg.action = hint.suggested_action
        msg.status = result.status
        msg.timestamp = self._stamp()
        msg.reason = result.reason
        self._pub_audit.publish(msg)
        self.get_logger().info(f'audit: {msg.action} {msg.status} {msg.reason}')


def _rule_to_fault_type(rule: str) -> str:
    return {
        'R1': 'ANOMALY',
        'R2': 'ANOMALY',     # R2 emits RESUME; the envelope exempts RESUME from cooldown
        'R3': 'LOG_PATTERN',
        'R4': 'CRASH',
    }.get(rule, 'UNKNOWN')


def main(args=None):
    rclpy.init(args=args)
    node = RecoveryNode()
    try:
        spin(node, STOP_THREAD_TIMEOUT_SEC)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
