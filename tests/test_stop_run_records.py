"""The published stop-test records must support the numbers in the docs."""
import json
from pathlib import Path

RUNS = {p.stem: json.loads(p.read_text()) for p in sorted(
    (Path(__file__).resolve().parents[1] / 'hardware_eval_20261017/native_stop').glob('*.json'))}
BAGS = {k: v['bag'] for k, v in RUNS.items() if 'bag' in v}


def test_only_move_and_stopmove_ever_reached_the_robot():
    assert len(RUNS) == 7 and len(BAGS) == 6
    for run, bag in BAGS.items():
        assert set(bag['sport_requests_by_api_id']) <= {'1003', '1008'}, run
        assert bag['responses_to_unknown_ids'] == 0, run
        assert bag['request_id_sequence_breaks'] == 0, run     # one sender only


def test_stopmove_acknowledgement_totals():
    acked = sum(b['responses_by_api_id_and_code'].get('1003:0', 0) for b in BAGS.values())
    assert acked == 277
    assert sum(b['requests_without_response'] for b in BAGS.values()) == 2


def test_no_move_after_the_fault():
    faulted = {k: b for k, b in BAGS.items() if 'move_after_fault' in b}
    assert len(faulted) == 4
    for run, bag in faulted.items():
        assert bag['move_after_fault'] == 0, run
        assert bag['first_request_after_fault']['api_id'] == 1003, run
