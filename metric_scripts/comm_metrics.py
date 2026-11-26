#!/usr/bin/env python3
"""comm_metrics.py -- inter-agent communication cost of one run, from its rosbag.

Every inter-drone message goes through the CA gateway, and the bag records each
drone's outbound queue (/<ns>/gateway_out, as2_msgs/LocalGenericMessage with
`type`, `agents` and the serialized `data`) and the per-type inbound topics
(/<ns>/<type>_in). No runtime instrumentation is needed.

Reported per run (and per drone in `per_drone`):
  msgs_<cat> / bytes_<cat>   messages and payload bytes sent, one count per
                             recipient, for cat in lock | auction | other
  lock_segments              path-lock acquisitions (one request burst each)
  lock_wait_total_s / _mean_s / _p95_s
                             time from a drone's lock request burst to the last
                             grant it needs (one per peer asked)

Lock waits are an approximation from message timing: a burst is the set of
requests a drone sends within BURST_S of each other, and it is satisfied by the
first n grants that drone receives afterwards (n = peers asked), or cut at the
next burst if fewer arrive.

Usage
-----
    python3 metric_scripts/comm_metrics.py <bag_dir> drone0 drone1 drone2 [-o comm.yaml]
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import argparse
import sys
from collections import defaultdict
from pathlib import Path

import yaml

BURST_S = 0.05

_CATEGORY = {
    'ca_lock_request': 'lock', 'ca_lock_grant': 'lock', 'ca_lock_release': 'lock',
    'bid': 'auction', 'auction_item_array': 'auction',
}


def _category(msg_type: str) -> str:
    return _CATEGORY.get(msg_type, 'other')


def _p95(values: list) -> float:
    if not values:
        return 0.0
    v = sorted(values)
    return float(v[min(len(v) - 1, int(round(0.95 * (len(v) - 1))))])


def _lock_waits(requests: list, grants: list) -> list:
    """requests: [(t, n_peers)], grants: [t], both sorted. Returns wait per burst."""
    bursts = []
    for t, n in requests:
        if bursts and t - bursts[-1][1] <= BURST_S:
            bursts[-1][1] = t
            bursts[-1][2] += n
        else:
            bursts.append([t, t, n])
    waits, gi = [], 0
    for bi, (t0, _, n_needed) in enumerate(bursts):
        t_next = bursts[bi + 1][0] if bi + 1 < len(bursts) else float('inf')
        while gi < len(grants) and grants[gi] < t0:
            gi += 1
        got, t_last = 0, t0
        while gi < len(grants) and grants[gi] < t_next and got < n_needed:
            t_last = grants[gi]
            got += 1
            gi += 1
        if got:
            waits.append(t_last - t0)
    return waits


def comm_metrics(bag_dir: Path, drones: list) -> dict:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from as2_msgs.msg import LocalGenericMessage

    out_topics = {f'/{d}/gateway_out': d for d in drones}
    grant_topics = {f'/{d}/ca_lock_grant_in': d for d in drones}

    reader = rosbag2_py.SequentialReader()
    storage = 'mcap' if any(Path(bag_dir).glob('*.mcap')) else 'sqlite3'
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(out_topics) + list(grant_topics)))

    sent = {d: defaultdict(lambda: [0, 0]) for d in drones}   # cat -> [msgs, bytes]
    requests = {d: [] for d in drones}
    grants = {d: [] for d in drones}
    while reader.has_next():
        topic, raw, ts = reader.read_next()
        t = ts * 1e-9
        if topic in grant_topics:
            grants[grant_topics[topic]].append(t)
            continue
        d = out_topics[topic]
        msg = deserialize_message(raw, LocalGenericMessage)
        n_rcpt = max(1, len(msg.agents))
        acc = sent[d][_category(msg.type)]
        acc[0] += n_rcpt
        acc[1] += n_rcpt * len(msg.data)
        if msg.type == 'ca_lock_request':
            requests[d].append((t, n_rcpt))

    per_drone, all_waits, totals = {}, [], defaultdict(int)
    for d in drones:
        waits = _lock_waits(sorted(requests[d]), sorted(grants[d]))
        all_waits += waits
        row = {}
        for cat in ('lock', 'auction', 'other'):
            m, b = sent[d][cat]
            row[f'msgs_{cat}'], row[f'bytes_{cat}'] = m, b
            totals[f'msgs_{cat}'] += m
            totals[f'bytes_{cat}'] += b
        row.update(lock_segments=len(waits), lock_wait_total_s=float(sum(waits)),
                   lock_wait_p95_s=_p95(waits))
        per_drone[d] = row
    return {
        **dict(totals),
        'lock_segments': len(all_waits),
        'lock_wait_total_s': float(sum(all_waits)),
        'lock_wait_mean_s': float(sum(all_waits) / len(all_waits)) if all_waits else 0.0,
        'lock_wait_p95_s': _p95(all_waits),
        'per_drone': per_drone,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description='Inter-agent communication metrics from a bag')
    parser.add_argument('bag_dir', type=Path)
    parser.add_argument('drones', nargs='+')
    parser.add_argument('-o', '--output', type=Path)
    args = parser.parse_args()
    res = comm_metrics(args.bag_dir, args.drones)
    text = yaml.dump(res, default_flow_style=False, sort_keys=False)
    if args.output:
        args.output.write_text(text)
    sys.stdout.write(text)


if __name__ == '__main__':
    main()
