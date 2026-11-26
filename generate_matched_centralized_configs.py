#!/usr/bin/env python3
"""
generate_matched_centralized_configs.py

For each decentralized run in a results directory, extract the failure
injection time(s) relative to the first EXECUTE, then write per-rep
centralized experiment YAMLs whose 'delay' matches those extracted times.

Usage:
    python3 generate_matched_centralized_configs.py

Output: experiments/matched_centralized/<scenario>_<count>_rN.yaml
Each file has a single 'runs:' entry with times: 1 and a concrete delay,
ready to pass directly to run_experiments.py:

    python3 run_experiments.py --config experiments/matched_centralized/FailRun_count2_r1.yaml \\
        --results results/run_1_drone_failure --timeout 300 --max-retries 2
"""

import re
import sys
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parent
RESULTS_ROOT = REPO_ROOT / 'results'
OUT_DIR = REPO_ROOT / 'experiments' / 'matched_centralized'

# (results_dir, base_name, scenario_stem, world_subdir, mission_subdir, has_drone_failure, has_panel_failure)
SCENARIOS = [
    dict(
        result_dir='run_1_drone_failure',
        base_name='FailRun',
        scenario_stem='FailRun',         # prefix in run dir names + file stems
        world_subdir='FailRun',
        mission_subdir='FailRun',
        has_drone_failure=True,
        has_panel_failure=False,
        default_lookback=3,
    ),
    dict(
        result_dir='run_multi_drone_failure',
        base_name='multi_drone_failure',
        scenario_stem='multi_drone_failure',
        world_subdir='multi_drone_failure',
        mission_subdir='multi_drone_failure',
        has_drone_failure=True,
        has_panel_failure=False,
        default_lookback=3,
    ),
    dict(
        result_dir='run_drone_panel_failure',
        base_name='multi_panel_drone_failure',
        scenario_stem='multi_panel_drone_failure',
        world_subdir='multi_panel_drone_failure',
        mission_subdir='multi_panel_drone_failure',
        has_drone_failure=True,
        has_panel_failure=True,
        default_lookback=3,
    ),
    dict(
        result_dir='run_multi_panel_failure',
        base_name='multi_panel_failure_runs',
        scenario_stem='multi_panel_failure_runs',
        world_subdir='multi_panel_failure_runs',
        mission_subdir='multi_panel_failure_runs',
        has_drone_failure=False,
        has_panel_failure=True,
        default_lookback=3,
    ),
]

# Pattern: <base>_<stem>_count<N>_decentralized_r<R>
RUN_RE = re.compile(r'^(.+)_count(\d+)_decentralized_r(\d+)$')


def _get_first_execute_ns(bag_path: Path) -> int | None:
    """Return the timestamp (ns) of the first MissionUpdate EXECUTE (action=0) in the bag."""
    import sqlite3
    db = bag_path / 'bag_0.db3'
    if not db.exists():
        return None
    con = sqlite3.connect(str(db))
    topic_row = con.execute(
        "SELECT id FROM topics WHERE name LIKE '%mission_update'"
    ).fetchone()
    if not topic_row:
        con.close()
        return None
    topic_id = topic_row[0]

    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    MissionUpdateMsg = get_message('as2_msgs/msg/MissionUpdate')

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('', '')
    )
    first_execute_ns = None
    while reader.has_next():
        topic, data, ts = reader.read_next()
        if 'mission_update' not in topic:
            continue
        try:
            msg = deserialize_message(data, MissionUpdateMsg)
            if msg.action == 0:
                first_execute_ns = ts
                break
        except Exception:
            pass
    return first_execute_ns


def extract_events(bag_path: Path) -> dict:
    """
    Read a decentralized bag and return:
      drone_failures: list of {'drone': str, 'delay_s': float}
        sorted by delay_s (relative to first EXECUTE)
      panel_failures: list of {'waypoint': str, 'delay_s': float}
        sorted by delay_s
    All times are in seconds relative to the first EXECUTE message.
    Near-simultaneous events within 2 s are collapsed to the earliest.
    """
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    MissionUpdateMsg = get_message('as2_msgs/msg/MissionUpdate')
    StringMsg = get_message('std_msgs/msg/String')

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id='sqlite3'),
        rosbag2_py.ConverterOptions('', '')
    )

    first_execute_ns: int | None = None
    raw_drone: list[tuple[int, str]] = []   # (timestamp_ns, drone_ns)
    raw_panel: list[tuple[int, str]] = []   # (timestamp_ns, waypoint_id)

    while reader.has_next():
        topic, data, ts = reader.read_next()

        if 'mission_update' in topic:
            try:
                msg = deserialize_message(data, MissionUpdateMsg)
                if msg.action == 0 and first_execute_ns is None:
                    first_execute_ns = ts
            except Exception:
                pass

        elif 'kb/add_fact' in topic and first_execute_ns is not None:
            try:
                msg = deserialize_message(data, StringMsg)
                parts = msg.data.split()
                if len(parts) >= 3:
                    if parts[1] == 'droneStatus' and parts[2] == 'failed':
                        raw_drone.append((ts, parts[0]))
                    elif parts[1] == 'panelStatus' and parts[2] == 'anomaly':
                        raw_panel.append((ts, parts[0]))
            except Exception:
                pass

    if first_execute_ns is None:
        return {'drone_failures': [], 'panel_failures': []}

    def cluster(events: list[tuple[int, str]]) -> list[tuple[float, str]]:
        """Collapse events within 2 s; return (delay_s, label) sorted by delay."""
        if not events:
            return []
        sorted_ev = sorted(events, key=lambda x: x[0])
        clustered = []
        i = 0
        while i < len(sorted_ev):
            ts0, label = sorted_ev[i]
            # collect all within 2 s of ts0
            j = i + 1
            while j < len(sorted_ev) and (sorted_ev[j][0] - ts0) / 1e9 <= 2.0:
                j += 1
            delay_s = (ts0 - first_execute_ns) / 1e9
            clustered.append((delay_s, label))
            i = j
        return clustered

    drone_clusters = cluster(raw_drone)
    panel_clusters = cluster(raw_panel)

    return {
        'drone_failures': [
            {'drone': label, 'delay_s': round(max(delay_s, 0.0), 2)}
            for delay_s, label in drone_clusters
        ],
        'panel_failures': [
            {'waypoint': label, 'delay_s': round(max(delay_s, 0.0), 2)}
            for delay_s, label in panel_clusters
        ],
    }


def build_run_entry(name: str, world_file: str, mission_file: str,
                    scenario: dict, events: dict) -> dict:
    """Build a single 'runs:' entry dict."""
    entry = {
        'name': name,
        'world_file': world_file,
        'mission_file': mission_file,
        'mode': 'centralized',
        'times': 1,
    }

    if scenario['has_drone_failure'] and events['drone_failures']:
        failures = [
            {'drone': f['drone'], 'delay': f['delay_s']}
            for f in events['drone_failures']
        ]
        entry['failure'] = failures if len(failures) > 1 else failures[0]

    if scenario['has_panel_failure'] and events['panel_failures']:
        reinspects = [
            {'delay': f['delay_s'], 'lookback': scenario['default_lookback']}
            for f in events['panel_failures']
        ]
        entry['reinspect'] = reinspects if len(reinspects) > 1 else reinspects[0]

    return entry


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    for sc in SCENARIOS:
        result_dir = RESULTS_ROOT / sc['result_dir']
        if not result_dir.is_dir():
            print(f'[skip] {result_dir} not found')
            continue

        # Group decentralized runs by count
        count_reps: dict[str, list[tuple[int, Path]]] = {}
        for run_dir in sorted(result_dir.iterdir()):
            if not run_dir.is_dir():
                continue
            m = RUN_RE.match(run_dir.name)
            if not m:
                continue
            _prefix, count_n, rep_n = m.group(1), m.group(2), int(m.group(3))
            key = f'count{count_n}'
            count_reps.setdefault(key, []).append((rep_n, run_dir))

        for count_key, reps in sorted(count_reps.items()):
            stem = f'{sc["scenario_stem"]}_{count_key}'
            world_file = f'config/exp_config/{sc["world_subdir"]}/{stem}.yaml'
            mission_file = f'missions/{sc["mission_subdir"]}/{stem}.yaml'

            # Check files exist
            if not (REPO_ROOT / world_file).exists():
                print(f'[warn] world file missing: {world_file}')
            if not (REPO_ROOT / mission_file).exists():
                print(f'[warn] mission file missing: {mission_file}')

            out_entries = []
            for rep_n, run_dir in sorted(reps, key=lambda x: x[0]):
                bag_dir = run_dir / 'bag'
                if not bag_dir.is_dir():
                    print(f'[warn] no bag in {run_dir.name}, skipping')
                    continue

                print(f'  extracting {run_dir.name} …', flush=True)
                try:
                    events = extract_events(bag_dir)
                except Exception as exc:
                    print(f'  [error] {run_dir.name}: {exc}')
                    continue

                print(f'    drone_failures={events["drone_failures"]} '
                      f'panel_failures={events["panel_failures"]}')

                cent_name = (
                    f'{sc["base_name"]}_{stem}_centralized_r{rep_n}'
                )
                entry = build_run_entry(
                    name=cent_name,
                    world_file=world_file,
                    mission_file=mission_file,
                    scenario=sc,
                    events=events,
                )
                out_entries.append(entry)

            if not out_entries:
                continue

            # One YAML per count (contains all reps as separate run entries)
            out_path = OUT_DIR / f'{sc["base_name"]}_{count_key}_centralized_matched.yaml'
            with open(out_path, 'w') as f:
                yaml.dump({'runs': out_entries}, f, default_flow_style=False, sort_keys=False)
            print(f'wrote {out_path} ({len(out_entries)} rep(s))')


if __name__ == '__main__':
    main()
