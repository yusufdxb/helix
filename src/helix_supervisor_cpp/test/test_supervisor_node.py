"""
Process-level tests of the native supervisor node.

Each test starts the real helix_supervisor executable as its own OS process
on an isolated, localhost-only DDS domain and plays every other party from an
in-process rclpy node. This covers what the core's unit tests cannot: the
lifecycle, the published hold stream, the operator release handshake, live
parameters and the epoch rules. No robot, no sink, no arbiter process.
"""
import os
import signal
import subprocess
import time

import pytest

# Forced, not defaulted: an exported ROS_DOMAIN_ID must not point these
# publishers at a live graph.
os.environ['ROS_DOMAIN_ID'] = os.environ.get('HELIX_PTEST_DOMAIN', '91')
os.environ['ROS_LOCALHOST_ONLY'] = '1'

rclpy = pytest.importorskip('rclpy')

from lifecycle_msgs.msg import Transition  # noqa: E402
from lifecycle_msgs.srv import ChangeState  # noqa: E402
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue  # noqa: E402
from rcl_interfaces.srv import SetParameters  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from helix_msgs.msg import (  # noqa: E402
    ArbiterStatus,
    FaultEvent,
    HelixHold,
    SupervisorStatus,
)
from helix_msgs.srv import ReleaseHold  # noqa: E402

NODE = '/helix_supervisor'
PEER = 'ptest_node'
CLOUD = 'rate_hz/utlidar_cloud'


def _exe() -> str:
    from ament_index_python.packages import get_package_prefix
    return os.path.join(get_package_prefix('helix_supervisor_cpp'), 'lib',
                        'helix_supervisor_cpp', 'helix_supervisor')


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class Rig:

    def __init__(self, tmp_path, **params):
        self.node = n = rclpy.create_node('helix_supervisor_ptest_driver')
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE)
        self.holds, self.status = [], []
        n.create_subscription(HelixHold, '/helix/hold', self.holds.append, qos)
        n.create_subscription(SupervisorStatus, '/helix/supervisor/status',
                              self.status.append, qos)
        self.pub_beat = n.create_publisher(String, '/helix/heartbeat', qos)
        self.pub_fault = n.create_publisher(FaultEvent, '/helix/faults', qos)
        self.pub_clear = n.create_publisher(FaultEvent, '/helix/fault_clear', qos)
        self.pub_arb = n.create_publisher(ArbiterStatus, '/helix/arbiter/status', qos)
        p = {'expected_nodes': f"['{PEER}']", 'actuation_enabled': 'true',
             'startup_grace_s': '20.0', 'clear_hold_s': '0.2'}
        p.update(params)
        cmd = [_exe(), '--ros-args']
        for k, v in p.items():
            cmd += ['-p', f'{k}:={v}']
        self.log_path = tmp_path / 'supervisor.log'
        self._log = open(self.log_path, 'w')
        self.proc = subprocess.Popen(cmd, stdout=self._log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
        self.beating = True
        self._next_beat = 0.0

    def close(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait(timeout=5)
        self._log.close()
        self.node.destroy_node()

    def spin(self, pred, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.beating and time.monotonic() >= self._next_beat:
                self.pub_beat.publish(String(data=PEER))
                self._next_beat = time.monotonic() + 0.05
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if pred():
                return True
        return False

    def call(self, srv, name, req, timeout=20.0):
        cli = self.node.create_client(srv, name)
        try:
            assert self.spin(cli.service_is_ready, timeout), f'{name} unavailable'
            fut = cli.call_async(req)
            assert self.spin(fut.done, timeout), f'{name} timed out'
            return fut.result()
        finally:
            self.node.destroy_client(cli)

    def transition(self, tid):
        req = ChangeState.Request()
        req.transition.id = tid
        return self.call(ChangeState, NODE + '/change_state', req).success

    def activate(self):
        assert self.transition(Transition.TRANSITION_CONFIGURE), self.log()
        assert self.transition(Transition.TRANSITION_ACTIVATE), self.log()
        assert self.spin(lambda: self.holds and self.status), self.log()

    def log(self):
        self._log.flush()
        return self.log_path.read_text(errors='replace')

    def state(self):
        return self.status[-1].state if self.status else None

    def reach(self, state, timeout=10.0):
        assert self.spin(lambda: self.state() == state, timeout), (self.state(), self.log())

    def fault(self, severity=2, ftype='ANOMALY', source=CLOUD):
        self.pub_fault.publish(FaultEvent(node_name=source, fault_type=ftype,
                                          severity=severity, detail='ptest'))

    def arbiter(self, epoch, latched=True, challenge='c:1'):
        self.pub_arb.publish(ArbiterStatus(
            reason='PROTECTIVE_HOLD' if latched else 'SOURCE', supervisor_epoch=epoch,
            protective_latched=latched, release_challenge=challenge))

    def release(self, **over):
        req = ReleaseHold.Request(supervisor_epoch=self.holds[-1].epoch,
                                  supervisor_revision=self.status[-1].revision,
                                  release_challenge='c:1')
        for k, v in over.items():
            setattr(req, k, v)
        return self.call(ReleaseHold, '/helix/supervisor/release', req)


@pytest.fixture
def make(tmp_path):
    rigs = []

    def _make(**params):
        rigs.append(Rig(tmp_path, **params))
        return rigs[-1]
    yield _make
    for r in rigs:
        r.close()


def test_holds_until_heartbeat_and_again_when_it_stops(make):
    r = make()
    r.beating = False
    r.activate()
    assert r.state() == 'STARTING' and r.holds[-1].hold and not r.holds[-1].healthy
    r.beating = True
    r.reach('NOMINAL')
    assert r.spin(lambda: r.holds[-1].healthy and not r.holds[-1].hold)
    r.beating = False
    assert r.spin(lambda: r.holds[-1].hold and not r.holds[-1].healthy, 5.0), r.log()
    assert r.holds[-1].fault_id == PEER


def test_fault_holds_until_cleared_and_released_by_the_operator(make):
    r = make()
    r.activate()
    r.reach('NOMINAL')
    r.fault()
    assert r.spin(lambda: r.holds[-1].hold, 5.0), r.log()
    assert r.holds[-1].fault_id == CLOUD
    r.fault(severity=1)                              # milder report, not a clear
    r.spin(lambda: False, 1.0)
    assert r.holds[-1].hold and r.state() != 'AWAIT_RELEASE'
    r.pub_clear.publish(FaultEvent(node_name=CLOUD, fault_type='ANOMALY'))
    r.reach('AWAIT_RELEASE')
    assert r.holds[-1].hold

    def status_seen():
        r.arbiter(r.holds[-1].epoch)
        return False
    r.spin(status_seen, 0.3)
    for bad in ({'supervisor_epoch': 1}, {'release_challenge': 'old'},
                {'supervisor_revision': 0}):
        r.arbiter(r.holds[-1].epoch)
        r.spin(lambda: False, 0.1)
        assert not r.release(**bad).success, bad
        assert r.holds[-1].hold
    r.arbiter(r.holds[-1].epoch)
    r.spin(lambda: False, 0.1)
    n = len(r.holds)
    res = r.release()
    assert res.success, res.message
    r.reach('NOMINAL')
    r.spin(lambda: False, 0.3)
    # The challenge is echoed exactly once, never by the periodic stream.
    assert [h.release_challenge for h in r.holds[n:]].count('c:1') == 1
    assert not r.holds[-1].hold


def test_release_is_refused_without_a_live_arbiter(make):
    r = make()
    r.activate()
    r.reach('NOMINAL')
    r.arbiter(r.holds[-1].epoch)
    r.spin(lambda: False, 0.8)                       # status older than 0.5 s
    assert not r.release().success


def test_wall_clock_step_back_does_not_silence_a_restarted_supervisor(make):
    """The arbiter still holds the epoch of a supervisor from a later wall clock."""
    r = make()
    r.activate()
    r.reach('NOMINAL')
    first = r.holds[-1].epoch
    later = first + 3600 * 10**9
    r.arbiter(later, latched=False)                  # a released, newer supervisor
    r.spin(lambda: False, 0.4)
    assert r.holds[-1].epoch == first, 'must not take over from a released arbiter'
    r.arbiter(later, latched=True)
    assert r.spin(lambda: r.holds[-1].epoch > later, 5.0), r.log()


def test_deactivation_and_shutdown_leave_a_hold_behind(make):
    r = make()
    r.activate()
    r.reach('NOMINAL')
    assert r.spin(lambda: not r.holds[-1].hold)
    epoch = r.holds[-1].epoch
    assert r.transition(Transition.TRANSITION_DEACTIVATE)
    assert r.spin(lambda: r.holds[-1].hold, 5.0)
    assert r.holds[-1].reason == 'SUPERVISOR_DEACTIVATING'
    assert r.transition(Transition.TRANSITION_ACTIVATE)
    assert r.spin(lambda: r.holds[-1].epoch > epoch, 5.0), 'a restart needs a new epoch'


def test_actuation_flag_applies_to_an_active_fault(make):
    r = make(actuation_enabled='false')
    r.activate()
    r.reach('NOMINAL')
    r.fault()
    r.reach('HOLD_REQUESTED')
    assert r.status[-1].would_hold and not r.holds[-1].hold
    p = Parameter(name='actuation_enabled', value=ParameterValue(
        type=ParameterType.PARAMETER_BOOL, bool_value=True))
    res = r.call(SetParameters, NODE + '/set_parameters', SetParameters.Request(parameters=[p]))
    assert res.results[0].successful
    assert r.spin(lambda: r.holds[-1].hold, 5.0), r.log()


@pytest.mark.parametrize('bad', [
    {'hold_rate_hz': '0.0'}, {'hold_rate_hz': '.inf'}, {'heartbeat_timeout_s': '.inf'},
    {'sink_feedback_timeout_s': '.nan'}])
def test_unsafe_configuration_is_refused(make, bad):
    r = make(**bad)
    assert not r.transition(Transition.TRANSITION_CONFIGURE)
    assert 'refusing to configure' in r.log()


def test_phm_advisory_is_recorded_but_never_holds(make):
    """Simulated /phm/health messages through the armed supervisor process."""
    from helix_diagnosis.phm_bridge import to_advisory_fault
    msg = {'header': {'stamp': {'sec': 1, 'nanosec': 0}, 'frame_id': ''}, 'state': 3,
           'score': 1.0, 'reason': 'collapse', 'source': 'phm_ood', 'suggested_action': 3}
    r = make()
    r.activate()
    r.reach('NOMINAL')
    assert r.spin(lambda: not r.holds[-1].hold)
    n = len(r.holds)
    # The second source imitates the metric that does stop the robot.
    for source in ('phm_ood', CLOUD):
        a = to_advisory_fault(dict(msg, source=source))
        for _ in range(20):
            r.pub_fault.publish(FaultEvent(
                node_name=a.node_name, fault_type=a.fault_type, severity=a.severity,
                detail=a.detail, timestamp=a.timestamp, context_keys=list(a.context_keys),
                context_values=list(a.context_values)))
            r.spin(lambda: False, 0.02)
    assert r.spin(lambda: len(r.status[-1].active_faults) == 2, 5.0), r.log()
    assert list(r.status[-1].active_faults) == ['ANOMALY:phm/phm_ood', f'ANOMALY:phm/{CLOUD}']
    assert list(r.status[-1].active_stop_worthy) == [0, 0]
    assert r.state() == 'NOMINAL' and not any(h.hold for h in r.holds[n:])
    r.fault()                                        # HELIX's own evidence still stops
    assert r.spin(lambda: r.holds[-1].hold, 5.0), r.log()
