#!/usr/bin/env python3
"""Split T_react into detection, fixed protocol hold and decision, per failure.

T_react (metrics.yaml `reassignment`) runs from the failure marker to the first
replanned EXECUTE reaching a survivor, but each method's recovery code sleeps a
fixed time before it starts deciding:

  decentralized / cbba  kb_handlers_reauction_colaware._do_failure_recovery:
                        PAUSE, sleep(3.0), then the re-auction
  oracle                _do_oracle_recovery: sleep(0.5) discovery, PAUSE burst,
                        sleep(0.5) settle, then the OR-Tools solve
  centralized (hybrid)  mission_executor._do_replan: STOP+PAUSE, sleep(0.3),
                        then the solve

All clocks start at the injection marker (KB `droneStatus failed` fact for the
auction family, the executor's STOP for the hybrid; both are written by the
injector itself, so neither includes a detection delay the other lacks):

  t_detect  = first PAUSE after injection - injection
  t_hold    = the method's coded sleeps after that PAUSE (constant)
  t_decide  = EXECUTE - first PAUSE - t_hold
  t_net     = t_react - t_hold  (= t_detect + t_decide)
  t_alloc   = the allocation alone (see allocation_time)
  t_overhead = t_react - t_alloc

Recovery communication (kappa), per failure, in the window
[injection, EXECUTE + KAPPA_SLACK_S]:

  k_msgs / k_bytes  inter-agent messages spent on the recovery: auction bids and
                    item announcements on the CA gateway (auction, CBBA; lock
                    traffic and panel re-auctions left out), or the central
                    planner's mission_update STOP/PAUSE/EXECUTE to every drone
                    (hybrid).  The auction family's own mission_update goes to
                    the drone itself and is local.  The oracle bypasses the
                    gateway on purpose (it is a bound), so it gets no kappa.
                    Redundant bids (a known state re-sent, see _BidFilter) and
                    the sender itself as receiver are not counted; the
                    unfiltered totals stay in k_msgs_raw / k_bytes_raw.
  m_lost            the failed drone's waypoints it had not flown over by the injection
                    (the work to redistribute, the same unit for every method)
  kappa = sum k_bytes / sum m_lost over the run's failures  [bytes/wp]

paired_metrics.py exposes t_alloc / t_overhead / kappa to paired_analysis.py
from the CSV this writes, so run this first.

Usage (inside the container, needs rclpy):
  python3 metric_scripts/react_breakdown.py results/campaign_S1_FailRun ... --out results/paired_analysis
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from evaluate_metrics import VISIT_THRESHOLD, read_bag  # noqa: E402
from paired_runs import _cache_path, _run_drones, iter_run_dirs  # noqa: E402

_EXECUTE, _PAUSE, _STOP = 0, 3, 5
KAPPA_SLACK_S = 2.0
_AUCTION_TYPES = ('bid', 'auction_item_array')
_KAPPA_METHODS = ('decentralized', 'cbba', 'nolock', 'centralized')
# Coded sleeps between the first PAUSE and the start of the decision (s)
HOLD = {'decentralized': 3.0, 'cbba': 3.0, 'nolock': 3.0, 'oracle': 0.5, 'centralized': 0.3}


def failure_marker(records, name: str, order: int = 0):
    """Injection time of `name`'s failure.  The hybrid's STOP is addressed to
    the failed drone; the KB `droneStatus failed` fact reaches every drone's KB
    without its subject, so with several failures pick the fact instant that
    the failed drone's own handler answers with a PAUSE to itself (<= 2 s)."""
    stops = [t for t, a in records[name].mission_update_actions if a == _STOP]
    if stops:
        return min(stops)
    facts = []
    for t in sorted(t for r in records.values() for t, pred, obj in r.kb_events
                    if pred == 'droneStatus' and obj.split()[:1] == ['failed']):
        if not facts or t - facts[-1] > 1.0:  # one fact, seen by every KB
            facts.append(t)
    own = [t for t, a in records[name].mission_update_actions if a == _PAUSE]
    for t in facts:
        if any(t - 0.01 <= tp <= t + 2.0 for tp in own):
            return t
    # oracle: no self-PAUSE; failures fire in progress order
    return facts[order] if order < len(facts) else None


def _kb(records, pred: str, word: str, lo: float, hi: float) -> list:
    return sorted(t for r in records.values() for t, p, o in r.kb_events
                  if p == pred and o.split()[:1] == [word] and lo <= t <= hi)


def allocation_time(records, method: str, t_inj: float, execute: float, pause):
    """Pure allocation latency, without orchestration:
    auction family: KB auctionStatus started -> last completed (every bidder);
    oracle: the solver's own `solveTime` fact;
    hybrid: EXECUTE - STOP - the 0.3 s hold (in-process solve, no messaging)."""
    if method == 'centralized':
        return None if pause is None else execute - pause - HOLD[method]
    if method == 'oracle':
        solves = [(t, o) for r in records.values() for t, p, o in r.kb_events
                  if p == 'solveTime' and t_inj <= t <= execute + 0.5]
        for _, o in sorted(solves):
            try:
                return float(o.split()[0].strip('"'))
            except (ValueError, IndexError):
                pass
        return None
    started = _kb(records, 'auctionStatus', 'started', t_inj, execute)
    if not started:
        return None
    done = _kb(records, 'auctionStatus', 'completed', started[0], min(execute, started[0] + 5.0))
    return done[-1] - started[0] if done else None


class _BidFilter:
    """Keeps only the bids a CBBA/auction peer actually needs to send.

    The as2_auction_behavior plugin base answers EVERY received bid with a bid
    to all participants, even when nothing changed and after convergence, so
    two peers ping-pong identical bids until the action ends (hundreds per
    recovery, bounded by link latency, not by the algorithm).  Counted here, as
    a consensus protocol would send them:
      (a) the sender's first bid, or one whose (y, z) differs from the last
          counted bid of that sender (new information), or
      (b) a reply to a peer whose latest counted bid disagrees with the
          sender's state and that the sender has not answered yet
          (the confirmation consensus needs).
    Everything else repeats a known state and is dropped."""

    def __init__(self):
        self.last = {}      # sender -> payload of its last counted bid
        self.answered = {}  # (sender, peer) -> peer payload already answered

    def keep(self, sender: str, data: bytes) -> bool:
        new_info = self.last.get(sender) != data
        stale = [p for p, d in self.last.items()
                 if p != sender and d != data and self.answered.get((sender, p)) != d]
        if not (new_info or stale):
            return False
        for p in stale:
            self.answered[(sender, p)] = self.last[p]
        self.last[sender] = data
        return True


def recovery_traffic(bag_dir: Path, drones: list, method: str) -> list:
    """(t, msgs, bytes, raw_msgs, raw_bytes) of every recovery-type inter-agent
    message in the bag.  msgs/bytes drop redundant bids (_BidFilter) and count
    only real receivers: the gateway skips the sender listed in `agents`."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from as2_msgs.msg import LocalGenericMessage

    if method == 'centralized':
        topics = [f'/{d}/mission_update' for d in drones]
    else:
        topics = [f'/{d}/gateway_out' for d in drones]
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    bids = _BidFilter()
    out = []
    while reader.has_next():
        topic, raw, ts = reader.read_next()
        if method == 'centralized':
            out.append((ts * 1e-9, 1, len(raw), 1, len(raw)))
            continue
        msg = deserialize_message(raw, LocalGenericMessage)
        data = bytes(msg.data)
        if msg.type not in _AUCTION_TYPES or b'panel_anomaly' in data:
            continue
        sender = topic.split('/')[1]
        n_raw = max(1, len(msg.agents))
        n = sum(1 for a in msg.agents if a.lstrip('/') != sender)
        if msg.type == 'bid' and not bids.keep(sender, data):
            n = 0
        out.append((ts * 1e-9, n, n * len(data), n_raw, n_raw * len(data)))
    return out


def lost_waypoints(records, failed: str, t_inj: float) -> int:
    """Waypoints assigned to `failed` that it has not flown over itself by t_inj
    (other drones' transits cross the coverage grid and would count as visits)."""
    pool = [(t, x, y) for t, x, y, _z in records[failed].poses if t <= t_inj]
    th2 = VISIT_THRESHOLD ** 2
    return sum(1 for (wx, wy) in records[failed].wp_assigned
               if not any((x - wx) ** 2 + (y - wy) ** 2 <= th2 for _t, x, y in pool))


def breakdown(run_dir: Path, rec: dict) -> list:
    method = rec['method']
    if method not in HOLD or not rec.get('failure'):
        return []
    drones = _run_drones(run_dir, rec['mission'])
    records = read_bag(run_dir / 'bag', drones)
    traffic = (recovery_traffic(run_dir / 'bag', drones, method)
               if method in _KAPPA_METHODS else None)
    out = []
    failures = sorted(rec['failure'], key=lambda f: f.get('at_progress', 0))
    for k, f in enumerate(failures):
        name = f['drone']
        if name not in records:
            continue
        t_inj = failure_marker(records, name, k)
        if t_inj is None:
            continue
        acts = sorted((t, a, ns) for ns, r in records.items()
                      for t, a in r.mission_update_actions if t >= t_inj - 1e-3)
        # The auction handler pauses the failed drone itself; in S4 a panel
        # re-inspection can pause and re-task survivors in the same seconds, so
        # prefer that PAUSE and skip any EXECUTE sent before the hold ends.
        pause = next((t for t, a, ns in acts if a == _PAUSE and ns == name),
                     next((t for t, a, _ in acts if a == _PAUSE), None))
        earliest = (pause if pause is not None else t_inj) + HOLD[method] - 0.05
        execute = next((t for t, a, ns in acts
                        if a == _EXECUTE and ns != name and t >= earliest), None)
        if execute is None:
            continue
        row = {'run': rec['run'], 'scenario': rec['scenario'], 'n': rec['n'],
               'method': method, 'rep': rec['rep'], 'failed': name,
               't_react': execute - t_inj, 't_hold': HOLD[method]}
        if pause is not None and pause <= execute:
            row['t_detect'] = pause - t_inj
            row['t_decide'] = execute - pause - HOLD[method]
        row['t_net'] = row['t_react'] - HOLD[method]
        row['t_alloc'] = allocation_time(records, method, t_inj, execute, pause)
        if row['t_alloc'] is not None:
            row['t_overhead'] = row['t_react'] - row['t_alloc']
        if traffic is not None:
            t_end = execute + KAPPA_SLACK_S
            win = [w[1:] for w in traffic if t_inj - 1e-3 <= w[0] <= t_end]
            row['k_msgs'] = sum(w[0] for w in win)
            row['k_bytes'] = sum(w[1] for w in win)
            row['k_msgs_raw'] = sum(w[2] for w in win)
            row['k_bytes_raw'] = sum(w[3] for w in win)
            row['m_lost'] = lost_waypoints(records, name, t_inj)
        out.append(row)
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('campaigns', nargs='+', type=Path)
    ap.add_argument('--out', type=Path, default=Path('results/paired_analysis'))
    args = ap.parse_args()
    rows = []
    for camp in args.campaigns:
        for run_dir in iter_run_dirs(camp):
            cache = _cache_path(run_dir)
            if not cache.exists():
                continue
            rec = json.loads(cache.read_text())
            if rec.get('state') != 'done':
                continue
            try:
                rows += breakdown(run_dir, rec)
            except Exception as e:  # noqa: BLE001
                print(f'{run_dir.name}: {e}', file=sys.stderr)
    import pandas as pd
    df = pd.DataFrame(rows)
    args.out.mkdir(parents=True, exist_ok=True)
    df.to_csv(args.out / 'react_breakdown.csv', index=False)
    cols = [c for c in ('t_react', 't_detect', 't_hold', 't_decide', 't_net', 't_alloc', 't_overhead',
                        'k_msgs', 'k_bytes', 'k_msgs_raw', 'k_bytes_raw', 'm_lost') if c in df]
    print(df.groupby(['scenario', 'n', 'method'])[cols].mean().round(2).to_string())
    print(df.groupby('method')[cols].describe().T.round(2).to_string())


if __name__ == '__main__':
    main()
