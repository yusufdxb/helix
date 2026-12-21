#!/usr/bin/env python3
"""Reduce native stop-test runs to what the documented claims need.

Raw robot recordings are not published. For every run directory this writes
run.json next to where the bag was: the runner's verdict and checks, its
low-rate events (requests, fault, hold, acks, release), and the complete
Sport request/response traffic of the bag as counts. It decodes the two
unitree_api messages directly, so it needs no ROS installation.

Usage: stop_run_reduce.py <out dir> <run dir>...
"""
from __future__ import annotations

import collections
import hashlib
import json
import sqlite3
import struct
import sys
from pathlib import Path

HIGH_RATE = ('state', 'odom')     # reduced to tests/fixtures/stop_guard_20261017.json


def messages(con: sqlite3.Connection, topic: str):
    return con.execute(
        'SELECT m.timestamp, m.data FROM messages m JOIN topics t ON t.id = m.topic_id '
        'WHERE t.name = ? ORDER BY m.timestamp', (topic,))


def identity(blob: bytes) -> tuple:
    """(id, api_id): the first two int64 of both unitree_api messages."""
    return struct.unpack_from('<qq', blob, 4)


def traffic(bag: Path) -> dict:
    db = next(bag.glob('*.db3'))
    con = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    requests = [(t, *identity(b)) for t, b in messages(con, '/api/sport/request')]
    replies = {}
    for _, blob in messages(con, '/api/sport/response'):
        rid, _api = identity(blob)
        replies.setdefault(rid, struct.unpack_from('<i', blob, 4 + 16)[0])
    faults = [t for t, _ in messages(con, '/helix/faults')]
    out = {
        'raw_bag_sha256': hashlib.sha256(db.read_bytes()).hexdigest(),
        'sport_requests_by_api_id': dict(sorted(collections.Counter(
            str(api) for _, _, api in requests).items())),
        'responses_by_api_id_and_code': dict(sorted(collections.Counter(
            f'{api}:{replies[rid]}' for _, rid, api in requests if rid in replies).items())),
        'requests_without_response': sum(1 for _, rid, _ in requests if rid not in replies),
        'request_id_sequence_breaks': sum(
            1 for a, b in zip(requests, requests[1:]) if b[1] != a[1] + 1),
        'responses_to_unknown_ids': len(set(replies) - {rid for _, rid, _ in requests}),
    }
    if faults:
        out['move_before_fault'] = sum(1 for t, _, a in requests if a == 1008 and t < faults[0])
        out['move_after_fault'] = sum(1 for t, _, a in requests if a == 1008 and t > faults[0])
        first = next((r for r in requests if r[0] > faults[0]), None)
        if first:
            out['first_request_after_fault'] = {
                'api_id': first[2], 'after_ms': round((first[0] - faults[0]) / 1e6, 2)}
    return out


def main() -> int:
    dest = Path(sys.argv[1])
    for run in map(Path, sys.argv[2:]):
        doc = {'run': run.name}
        evidence = run / 'evidence' / 'evidence.json'
        if evidence.exists():
            d = json.loads(evidence.read_text())
            d['args'].pop('out', None)
            events = d.pop('events')
            doc.update(d)
            doc['high_rate_events_removed'] = {
                k: sum(1 for e in events if e['kind'] == k) for k in HIGH_RATE}
            doc['events'] = [e for e in events if e['kind'] not in HIGH_RATE]
        if (run / 'bag').exists():
            doc['bag'] = traffic(run / 'bag')
        out = dest / f'{run.name}.json'
        body = {k: v for k, v in doc.items() if k != 'events'}
        text = json.dumps(body, indent=1)
        if 'events' in doc:
            rows = ',\n  '.join(json.dumps(e) for e in doc['events'])
            text = text[:-2] + ',\n "events": [\n  ' + rows + '\n ]\n}'
        json.loads(text)
        out.write_text(text + '\n')
        print(out.name, doc.get('verdict'), doc.get('bag', {}).get('sport_requests_by_api_id'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
