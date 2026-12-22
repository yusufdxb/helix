"""
RecoveryNode lifecycle node.

The only node in HELIX that publishes actuation commands.
All safety checks live here: enable flag, per-fault cooldown, action allowlist.
twist_mux fail-safe handles the case where this node crashes (input times out).
"""
from dataclasses import dataclass
from typing import Dict, Optional

import rclpy
from geometry_msgs.msg import Twist
from helix_core.heartbeat import Heartbeat
from helix_core.timebase import ElapsedClock, create_elapsed_timer
from rclpy.lifecycle import LifecycleNode, State, TransitionCallbackReturn

from helix_msgs.msg import RecoveryAction, RecoveryHint

ACTION_STOP = 'STOP_AND_HOLD'
ACTION_RESUME = 'RESUME'
ACTION_LOG_ONLY = 'LOG_ONLY'

ALLOWED_ACTIONS = {ACTION_STOP, ACTION_RESUME, ACTION_LOG_ONLY}

# LOG_ONLY is allowlisted but never actuates.
PUBLISHING_ACTIONS = {ACTION_STOP, ACTION_RESUME}

PUBLISH_HZ: float = 20.0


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

    def evaluate(self, action: str, fault_type: str, now: float) -> EnvelopeResult:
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
            if last is not None and (now - last) < self.cooldown_seconds:
                return EnvelopeResult('SUPPRESSED_COOLDOWN', False,
                                      f'cooldown active for {fault_type} ({now - last:.2f}s)')
            self._last_action_time[fault_type] = now
        publish = action in PUBLISHING_ACTIONS
        return EnvelopeResult('ACCEPTED', publish, f'action {action} accepted')


class RecoveryNode(LifecycleNode):

    def __init__(self):
        super().__init__('helix_recovery_node')
        self._heartbeat = Heartbeat(self)
        self.declare_parameter('enabled', False)
        self.declare_parameter('cooldown_seconds', 5.0)
        self.declare_parameter('allowed_actions', sorted(ALLOWED_ACTIONS))

        self._elapsed = ElapsedClock(self)
        self._envelope: Optional[SafetyEnvelope] = None
        self._sub = None
        self._pub_cmd = None
        self._pub_audit = None
        self._publish_timer = None

        # Recovery state
        self._current_action: Optional[str] = None     # ACTION_STOP when holding; None when idle
        self._last_fault_type: Optional[str] = None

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
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: State) -> TransitionCallbackReturn:
        self._heartbeat.start()
        self._sub = self.create_subscription(RecoveryHint, '/helix/recovery_hints', self._on_hint, 10)
        # Publish-timer is idle until _current_action set to STOP.
        self._publish_timer = create_elapsed_timer(self, 1.0 / PUBLISH_HZ, self._on_publish_tick)
        return super().on_activate(state)

    def on_deactivate(self, state: State) -> TransitionCallbackReturn:
        self._heartbeat.stop()
        if self._sub is not None:
            self.destroy_subscription(self._sub)
            self._sub = None
        if self._publish_timer is not None:
            self._publish_timer.cancel()
            self._publish_timer = None
        # Drop any in-progress hold so a later re-activate cannot resurrect a
        # stale STOP with no live fault behind it.
        self._current_action = None
        return super().on_deactivate(state)

    def on_cleanup(self, state: State) -> TransitionCallbackReturn:
        """Destroy publishers created in on_configure; return to unconfigured."""
        if self._pub_cmd is not None:
            self.destroy_publisher(self._pub_cmd)
            self._pub_cmd = None
        if self._pub_audit is not None:
            self.destroy_publisher(self._pub_audit)
            self._pub_audit = None
        self._envelope = None
        self._current_action = None
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: State) -> TransitionCallbackReturn:
        """Release resources on shutdown from any lifecycle state."""
        return self.on_cleanup(state)

    def _stamp(self) -> float:
        """ROS time for the audit message; not for measuring durations."""
        return self.get_clock().now().nanoseconds / 1e9

    def _on_hint(self, msg: RecoveryHint) -> None:
        # Cooldown is keyed by fault_type. RecoveryHint carries no fault_type,
        # so rule_matched is the proxy (R1 -> ANOMALY, R3 -> LOG_PATTERN,
        # R4 -> CRASH). R2 emits RESUME, which the envelope exempts from
        # cooldown, so its key is never consulted.
        fault_type = _rule_to_fault_type(msg.rule_matched)
        result = self._envelope.evaluate(msg.suggested_action, fault_type, self._elapsed.now())
        self._audit(msg, result)
        if not result.publish:
            return
        if msg.suggested_action == ACTION_STOP:
            self._current_action = ACTION_STOP
        elif msg.suggested_action == ACTION_RESUME:
            self._current_action = None

    def _on_publish_tick(self) -> None:
        if self._current_action == ACTION_STOP:
            t = Twist()   # zero velocity
            self._pub_cmd.publish(t)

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
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
