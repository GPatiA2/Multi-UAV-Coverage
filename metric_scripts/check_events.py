#!/usr/bin/env python3
"""check_events.py -- verify when the scheduled events actually fired in a run.

For each run dir (results/<campaign>/<run>/ with bag/ and events.yaml), reports
the fleet progress (distinct coverage waypoints visited by pose, as the
injectors measure it) at each injected event, next to the scheduled value:
  * drone failure  -> first '<drone> droneStatus failed' KB fact, or the STOP
                      mission_update to that drone (mission_executor.py)
  * panel anomaly  -> first '<wp> panelStatus anomaly' KB fact, or the PAUSE
                      broadcast of a re-inspection (mission_executor.py)
plus allocator markers found in the bag: pathRank facts, oracle solveTime, and
the CBBA 'bundle_size=' log line.

Usage: python3 metric_scripts/check_events.py results/pilot/pilot_*
"""

import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))


def check(run_dir: Path) -> dict:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    from generate_failure_schedule import mission_waypoints, world_initial_positions
    from utils.waypoint_progress import WaypointProgressTracker

    ev = yaml.safe_load((run_dir / 'events.yaml').read_text())
    mission = next(Path('missions').rglob(f"{ev['mission']}.yaml"))
    world = next(Path('config/exp_config').rglob(f"{ev['mission']}.yaml"))
    spec = yaml.safe_load(mission.read_text())
    drones = [str(u) for u in spec['uavList']]
    tracker = WaypointProgressTracker(mission_waypoints(spec, world_initial_positions(world)))

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(run_dir / 'bag'), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    want = ({f'/{d}/self_localization/pose' for d in drones} | {f'/{d}/kb/add_fact' for d in drones}
            | {f'/{d}/mission_update' for d in drones} | {'/rosout'})
    reader.set_filter(rosbag2_py.StorageFilter(topics=[t for t in want if t in types]))
    fired, markers, paused_all = [], {'pathRank': 0, 'oracle': [], 'bundle_size': set()}, {}
    while reader.has_next():
        topic, raw, ts = reader.read_next()
        msg = deserialize_message(raw, get_message(types[topic]))
        if topic.endswith('/pose'):
            tracker.mark_near(msg.pose.position.x, msg.pose.position.y)
            continue
        n, tot = tracker.progress()
        prog = n / max(tot, 1)
        if topic == '/rosout':
            if 'bundle_size=' in msg.msg:
                markers['bundle_size'].add(msg.msg.split('bundle_size=')[1].split(',')[0])
            continue
        if topic.endswith('/add_fact'):
            for line in msg.data.split('\n'):
                p = line.split()
                if len(p) >= 3 and p[1] == 'droneStatus' and p[2] == 'failed':
                    fired.append(('failure', p[0], prog))
                elif len(p) >= 3 and p[1] == 'panelStatus' and p[2] == 'anomaly':
                    fired.append(('panel', p[0], prog))
                elif len(p) >= 2 and p[1] == 'pathRank':
                    markers['pathRank'] += 1
                elif len(p) >= 3 and p[0] == 'oracle' and p[1] == 'solveTime':
                    markers['oracle'].append(float(p[2].strip('"')))
            continue
        # mission_executor.py: STOP to a drone = failure; PAUSE to all at once = re-inspection
        d = topic.split('/')[1]
        if msg.action == msg.STOP and ev['mode'] == 'centralized':
            fired.append(('failure', d, prog))
        elif msg.action == msg.PAUSE and ev['mode'] == 'centralized':
            paused_all.setdefault(round(ts * 1e-9, 1), set()).add(d)
    if ev['mode'] == 'centralized':
        stops = {round(p, 3) for k, _, p in fired if k == 'failure'}
        for t, ds in sorted(paused_all.items()):
            fired.append(('pause', ','.join(sorted(ds)), None))
    # one entry per event (KB facts are broadcast to every drone's KB)
    seen, uniq = set(), []
    for k, who, p in fired:
        if (k, who) not in seen:
            seen.add((k, who))
            uniq.append((k, who, p))
    return {'scheduled': {'failure': [(f['drone'], f['at_progress']) for f in ev['failure']],
                          'panel': [(r.get('waypoint'), r['at_progress']) for r in ev['reinspect']]},
            'fired': uniq, 'pathRank_facts': markers['pathRank'],
            'oracle_solve_s': markers['oracle'], 'cbba_bundle_size': sorted(markers['bundle_size'])}


if __name__ == '__main__':
    for d in sys.argv[1:]:
        r = check(Path(d))
        fired = '  '.join(f'{k}:{w}@{p:.0%}' if p is not None else f'{k}:{w}' for k, w, p in r['fired'])
        print(f"{Path(d).name:24s} sched={r['scheduled']}  fired: {fired}  "
              f"pathRank={r['pathRank_facts']} oracle={r['oracle_solve_s']} L_t={r['cbba_bundle_size']}")
