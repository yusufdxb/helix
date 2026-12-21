"""PHM status messages reach the HELIX fault trail and never cause a stop."""
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'helix_diagnosis'))

from helix_diagnosis.phm_bridge import PhmStatusError, to_advisory_fault  # noqa: E402
from helix_diagnosis.rules import SEVERITY_WARN, STATE_IDLE, evaluate  # noqa: E402

from helix_diagnosis import phm_bridge  # noqa: E402

FIXTURES = ROOT / 'tests' / 'fixtures' / 'phm'
SIM = [json.loads(line) for line in (FIXTURES / 'phm_health_sim.jsonl').read_text().splitlines()]


def _status(**over):
    msg = {'header': {'stamp': {'sec': 10, 'nanosec': 500_000_000}, 'frame_id': ''},
           'state': 3, 'score': 1.0, 'reason': 'collapse', 'source': 'phm_ood',
           'suggested_action': 3}
    msg.update(over)
    return msg


def test_adapter_uses_the_real_phm_message_definition():
    fields, constants = [], {'STATE': {}, 'ACTION': {}}
    for line in (FIXTURES / 'PolicyHealthStatus.msg').read_text().splitlines():
        decl = line.split('#')[0].strip()
        if not decl:
            continue
        name = decl.split()[1]
        if '=' in name:
            key, value = name.split('=')
            group, _, label = key.partition('_')
            constants[group][int(value)] = label
        else:
            fields.append(name)
    assert tuple(fields) == phm_bridge.FIELDS
    assert constants == {'STATE': phm_bridge.STATES, 'ACTION': phm_bridge.ACTIONS}


def test_messages_from_the_real_phm_arbiter_convert():
    faults = [to_advisory_fault(m) for m in SIM]
    assert [m['state'] for m in SIM] == [0, 1, 2, 3, 3, 0]
    assert [f is None for f in faults] == [True, False, False, False, False, True]
    assert [f.context_values[1] for f in faults if f] == ['DEGRADED', 'INTERVENE', 'STOP', 'STOP']
    assert all(f.node_name == 'phm/phm_ood' and f.severity == SEVERITY_WARN for f in faults if f)


@pytest.mark.parametrize('state', [1, 2, 3])
@pytest.mark.parametrize('action', [0, 1, 2, 3, 4])
@pytest.mark.parametrize('source', ['phm_ood', '', 'rate_hz/utlidar_cloud', 'utlidar_rate'])
def test_no_status_matches_any_helix_rule(state, action, source):
    fault = to_advisory_fault(_status(state=state, suggested_action=action, source=source))
    assert evaluate(fault, None, STATE_IDLE) is None


@pytest.mark.parametrize('bad', [
    {'state': 4}, {'state': 'STOP'}, {'state': True}, {'suggested_action': 5},
    {'score': float('nan')}, {'score': 1.5}, {'score': '1'}, {'source': None},
    {'header': {}}, {'verdict': 'CRITICAL'}])
def test_malformed_status_is_rejected(bad):
    with pytest.raises(PhmStatusError):
        to_advisory_fault(_status(**bad))
