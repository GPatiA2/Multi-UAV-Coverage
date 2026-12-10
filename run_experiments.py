#!/usr/bin/env python3
"""
run_experiments.py -- batch simulation runner with automatic metrics and plots.

For each SimConfig it:
  1. Launches the AS2 stack        (./launch_as2.bash)
  2. Waits for nodes to be ready   (polls for pose topics)
  3. Records a rosbag              (ros2 bag record)
  4. Runs the mission script       (waits for completion)
  5. Stops the bag recorder
  6. Stops the stack               (./stop.bash)
  7. Computes metrics              (evaluate_metrics)
  8. Generates a trajectory plot   (plot_simulation_goto2)

Results land in results/<run_name>/:
    bag/          rosbag directory
    metrics.txt   text report
    trajectory.png

A comparison table across all runs is printed at the end.

Usage
-----
    python3 run_experiments.py
    python3 run_experiments.py --results-dir /tmp/exp
    python3 run_experiments.py --stack-wait 25
    python3 run_experiments.py --timeout 300 --max-retries 2
    python3 run_experiments.py --config failed_experiments.yaml   # relaunch failures
"""

__authors__ = 'Guillermo GP-Lenza'
__license__ = 'BSD-3-Clause'

import argparse
import importlib.util
import json
import os
import random
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass, field, replace
from io import StringIO
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import yaml

SCRIPT_DIR = Path(__file__).parent

try:  # optional live status for dashboard/server.py
    from dashboard import run_status
except Exception:
    run_status = None


def _phase(name: str) -> None:
    if run_status is not None:
        run_status.phase(name)


class MissionTimeoutError(Exception):
    """Raised when a mission script exceeds the per-experiment timeout."""


# ---------------------------------------------------------------------------
# Experiment configuration
# ---------------------------------------------------------------------------

@dataclass
class SimConfig:
    name: str          # unique run identifier
    world_file: Path   # passed to launch_as2.bash -w
    mission_file: Path # YAML mission file
    # 'centralized'   → mission_executor.py  (tracks waypoints, replans on failure internally)
    # 'decentralized' → send_mission.py      (auction-based; greedy_sequential plugin)
    # 'cbba'          → send_mission.py      (auction-based; CBBA consensus plugin)
    mode: str = 'centralized'
    # top-level key overrides injected into the mission YAML before sending
    params: dict = field(default_factory=dict)
    # per-layer field overrides keyed by layer name (e.g. {'Area': {'streetSpacing': 2.0}})
    layer_params: dict = field(default_factory=dict)
    # failure injection shorthand — overrides any failure_injection in the base mission YAML.
    # A list of entries, one per failed drone (all injected into the same run); a bare dict
    # (single failure) is also accepted and normalized to a one-element list.
    # centralized:   {drone: 'drone0', at_waypoint: 3}  → injected into YAML failure_injection
    # decentralized/cbba: {drone: 'drone0', delay: 20.0} → KB topic publish after delay seconds
    failure: Optional[List[dict]] = None
    # number of times to repeat this run; metrics are averaged with std across repetitions
    times: int = 1
    # reinspect (panel anomaly) injection shorthand — a list of entries, one per
    # anomaly (all injected into the same run); a bare dict is also accepted and
    # normalized to a one-element list.
    # centralized:   {lookback: 3, delay: 30.0}            → re-visit the last N waypoints
    # decentralized/cbba: {waypoint: 'wp_3', delay: 30.0}  → KB topic publish after delay seconds
    reinspect: Optional[List[dict]] = None
    # seeded failure schedule (generate_failure_schedule.py). When set, the
    # scheduled `failure` / `reinspect` for (mission stem, rep) replace the
    # entry's own, so every method sees the same events in the same rep.
    failure_schedule: Optional[Path] = None
    # 1-based index of the first repetition (rep r of `times` uses rep + r); selects
    # the schedule row. Only set explicitly when relaunching a failed run.
    rep: int = 1
    # JSON from oracle/precompute_initial_routes.py: send_mission.py starts from these
    # routes instead of an initial auction (S0 oracle runs)
    initial_routes: Optional[Path] = None
    # extra options for config/kb_handlers_*.py on top of the mode's (_KB_OPTS)
    kb_opts: dict = field(default_factory=dict)


DEFAULT_CONFIG_FILE = SCRIPT_DIR / 'experiments.yaml'

# Modes that use send_mission.py (auction-based) rather than mission_executor.py.
# All share the KB/monitor/path-lock architecture and differ only in the options
# below (and the allocator plugin selected by _BEHAVIOR_CONFIG):
#   decentralized  single-round auction (proposed method)
#   cbba           canonical CBBA allocator, following CBBA's own route order
#   nolock         auction without the pairwise path-lock (ablation)
#   norecovery     auction; a failed drone's waypoints are not reassigned (lower bound)
#   oracle         auction; Type I recovery re-plans everything left with the OR-Tools
#                  min-max VRP (upper bound; solve time logged as `oracle solveTime`)
_AUCTION_MODES = ('decentralized', 'cbba', 'nolock', 'norecovery', 'oracle')

# Per-mode overrides for config/kb_handlers_*.py (see its "Run options" docstring)
_KB_OPTS: dict = {
    'decentralized': {},
    'cbba':          {'route_order': 'allocator'},
    'nolock':        {'path_lock': False},
    'norecovery':    {'recovery': False},
    'oracle':        {'recovery_allocator': 'oracle'},
}
# Per-worker overrides (set by run_parallel.bash so parallel stacks don't share files)
KB_OPTS_FILE = Path(os.environ.get('KB_HANDLER_OPTS', SCRIPT_DIR / '.kb_handler_opts.json'))
LAUNCH_LOG = Path(os.environ.get('LAUNCH_LOG', SCRIPT_DIR / 'launch.log'))

# Map from mode to the behavior config file that must be loaded by the stack
_BEHAVIOR_CONFIG: dict = {
    'cbba':          'config/config_cbba.yaml',
    # centralized and decentralized use the default config/config.yaml
}


def _as_dict_list(value) -> Optional[List[dict]]:
    """Normalize a shorthand field (bare dict or list of dicts) to a list.

    Used for both `failure` (per-drone failures) and `reinspect` (panel
    anomalies) — either accepts a bare dict (single entry, legacy form) or a
    list of dicts (multiple entries injected into the same run), or None/empty.
    """
    if not value:
        return None
    return list(value) if isinstance(value, list) else [value]


def _expand_entry(entry: dict) -> List[SimConfig]:
    """Expand a single experiments.yaml entry into one or more SimConfigs.

    mission_dir expands to all *.yaml files in that directory.
    modes (list) expands to one run per mode.
    Both together produce the full cross-product.
    Run names are auto-suffixed to stay unique.
    """
    base_name = entry['name']

    if 'mission_dir' in entry:
        mission_files = sorted(Path(entry['mission_dir']).glob(entry.get('mission_glob', '*.yaml')))
        if not mission_files:
            print(f'[run_experiments] warning: no .yaml files found in {entry["mission_dir"]}')
        multi_files = True
    else:
        mission_files = [Path(entry['mission_file'])]
        multi_files = False

    # world_dir mirrors mission_dir's filenames 1:1 (same slug, parallel directory) so
    # each variant gets its own world config. Falls back to a single world_file shared
    # across all mission files for older/hand-written entries.
    world_dir = entry.get('world_dir')

    modes = entry.get('modes') or [entry.get('mode', 'centralized')]
    # mode_suffix: keep the _<mode> suffix with a single mode, so a rerun of one method
    # writes to the same run names as the original multi-mode campaign
    multi_modes = len(modes) > 1 or bool(entry.get('mode_suffix'))

    configs = []
    for mf in mission_files:
        world_file = Path(world_dir) / mf.name if world_dir else Path(entry['world_file'])
        for mode in modes:
            if multi_files and multi_modes:
                name = f'{base_name}_{mf.stem}_{mode}'
            elif multi_files:
                name = f'{base_name}_{mf.stem}'
            elif multi_modes:
                name = f'{base_name}_{mode}'
            else:
                name = base_name

            configs.append(SimConfig(
                name=name,
                world_file=world_file,
                mission_file=mf,
                mode=mode,
                params=entry.get('params') or {},
                layer_params=entry.get('layer_params') or {},
                failure=_as_dict_list(entry.get('failure')),
                reinspect=_as_dict_list(entry.get('reinspect')),
                times=int(entry.get('times', 1)),
                failure_schedule=(Path(entry['failure_schedule'])
                                  if entry.get('failure_schedule') else None),
                rep=int(entry.get('rep', 1)),
                initial_routes=(Path(entry['initial_routes_dir']) / f'{mf.stem}.json'
                                if entry.get('initial_routes_dir') else None),
                kb_opts=entry.get('kb_opts') or {},
            ))
    return configs


def load_configs(path: Path) -> List[SimConfig]:
    data = yaml.safe_load(path.read_text())
    configs = []
    for entry in data.get('runs', []):
        configs.extend(_expand_entry(entry))
    return configs


def _parse_mission_yaml(mission_file: Path) -> dict:
    return yaml.safe_load(mission_file.read_text())


def _apply_params(payload: dict, params: dict, layer_params: dict,
                  failure: Optional[List[dict]], mode: str,
                  reinspect: Optional[List[dict]] = None) -> dict:
    """Return a new payload dict with all overrides merged in.

    failure_injection and panel_failure_injection are only written into the
    YAML for centralized mode; decentralized handling is done at runtime via
    KB topics.
    """
    import copy
    result = copy.deepcopy(payload)
    result.update(params)
    if layer_params:
        for layer in result.get('layers', []):
            overrides = layer_params.get(layer.get('name'))
            if overrides:
                layer.update(overrides)
    if failure and mode == 'centralized':
        # mission_executor.py checks 'delay' before 'at_progress', so a
        # progress-based entry must not carry the injector's delay fields.
        result['failure_injection'] = {
            f['drone']: {k: v for k, v in f.items()
                         if k != 'drone'
                         and not ('at_progress' in f and k in ('delay', 'max_delay', 'min_delay'))}
            for f in failure
        }
    if reinspect and mode == 'centralized':
        # 'xyz' (seeded schedule): re-inspect that panel, as the decentralized
        # methods do; without it the executor falls back to the lookback re-visit
        result['panel_failure_injection'] = [
            {'at_progress': float(r['at_progress']), 'lookback': int(r.get('lookback', 3)),
             **({'xyz': [float(c) for c in r['xyz']]} if r.get('xyz') is not None else {})}
            if 'at_progress' in r else
            {'delay': float(r.get('delay', 30.0)), 'lookback': int(r.get('lookback', 3))}
            for r in reinspect
        ]
    return result


def _effective_payload(config: SimConfig) -> dict:
    payload = _parse_mission_yaml(SCRIPT_DIR / config.mission_file)
    return _apply_params(payload, config.params, config.layer_params,
                         config.failure, config.mode, config.reinspect)


def _write_kb_opts(config: SimConfig, payload: dict) -> None:
    """Point the KB handlers at this run's method and flight params.

    Flight params come from the mission's first Area layer so the auction-based
    methods fly the same height/speed/sweep as mission_executor.py.
    """
    area = next((l for l in payload.get('layers', []) if l.get('name') == 'Area'), {})
    opts = {
        'height': float(area.get('height', payload.get('takeoff_height', 2.0))),
        'speed': float(area.get('speed', 1.0)),
        'col_orientation': float(area.get('orientation', 90.0)),
        'col_spacing': float(area.get('streetSpacing', 1.0)),
        **_KB_OPTS.get(config.mode, {}),
        **config.kb_opts,
    }
    KB_OPTS_FILE.write_text(json.dumps(opts))
    print(f'  [kb] handler options: {opts}', flush=True)


def _clear_kb_opts() -> None:
    # Never leave simulation options behind for a later real flight.
    KB_OPTS_FILE.unlink(missing_ok=True)


def _drones_from_payload(payload: dict) -> List[str]:
    return [str(u) for u in payload.get('uavList', [])]


def _failed_drone_from_payload(payload: dict) -> Optional[str]:
    fi = payload.get('failure_injection')
    return next(iter(fi)) if fi else None


def _resolve_random_drone(failure: Optional[List[dict]],
                          drones: List[str]) -> Optional[List[dict]]:
    """Replace any failure['drone'] == 'random' entries with distinct random drones.

    Drones already pinned by an explicit (non-random) entry are excluded from the
    random pool so two failure entries don't collide on the same drone.
    """
    if not failure or not any(f.get('drone') == 'random' for f in failure):
        return failure
    pinned = {f['drone'] for f in failure if f.get('drone') != 'random'}
    pool = [d for d in drones if d not in pinned]
    resolved = []
    for f in failure:
        if f.get('drone') == 'random':
            choice = random.choice(pool) if pool else random.choice(drones)
            if choice in pool:
                pool.remove(choice)
            f = {**f, 'drone': choice}
            print(f'  [failure] randomly selected drone: {choice}', flush=True)
        resolved.append(f)
    return resolved


_DEFAULT_MAX_RANDOM_DELAY = 30.0


_DEFAULT_MIN_RANDOM_DELAY = 0.0


def _resolve_random_delay(entries: Optional[List[dict]], label: str) -> Optional[List[dict]]:
    """Replace any entry['delay'] == 'random' with a delay drawn uniformly
    from [min_delay, max_delay]. Shared by drone-failure entries
    (decentralized-only delay) and reinspect/panel-anomaly entries (delay used
    in both modes).

    After resolution, 'delay' holds the concrete float (used as a minimum
    wait before progress polling begins); 'max_delay' is kept in the entry as
    a safety cap for the polling loop; 'min_delay' is stripped.
    min_delay defaults to 0 and guards against a failure firing too early
    (e.g. before the drones have even taken off).
    """
    if not entries or not any(e.get('delay') == 'random' for e in entries):
        return entries
    resolved = []
    for e in entries:
        if e.get('delay') == 'random':
            min_delay = float(e.get('min_delay', _DEFAULT_MIN_RANDOM_DELAY))
            max_delay = float(e.get('max_delay', _DEFAULT_MAX_RANDOM_DELAY))
            if min_delay > max_delay:
                print(f'  [{label}] WARNING: min_delay ({min_delay:.1f}s) > max_delay '
                      f'({max_delay:.1f}s) — swapping them', flush=True)
                min_delay, max_delay = max_delay, min_delay
            delay = random.uniform(min_delay, max_delay)
            e = {k: v for k, v in e.items() if k not in ('delay', 'min_delay')}
            e['delay'] = delay
            print(f'  [{label}] randomly selected delay: {delay:.1f}s '
                  f'(bounded to [{min_delay:.1f}, {max_delay:.1f}]s)', flush=True)
        resolved.append(e)
    return resolved


_DEFAULT_PROGRESS_RANGE = (0.2, 0.6)


def _resolve_random_progress(entries: Optional[List[dict]], label: str) -> Optional[List[dict]]:
    """Replace any entry['at_progress'] == 'random' with a float drawn from
    _DEFAULT_PROGRESS_RANGE. Used by decentralized failure injection to pick
    a random point in the mission's progress at which to inject the failure.
    """
    if not entries or not any(e.get('at_progress') == 'random' for e in entries):
        return entries
    resolved = []
    for e in entries:
        if e.get('at_progress') == 'random':
            lo, hi = _DEFAULT_PROGRESS_RANGE
            prog = random.uniform(lo, hi)
            e = {**e, 'at_progress': prog}
            print(f'  [{label}] randomly selected at_progress: {prog:.2f} '
                  f'(inject when {prog:.0%} of waypoints are finished)', flush=True)
        resolved.append(e)
    return resolved


# ---------------------------------------------------------------------------
# Seeded failure schedule
# ---------------------------------------------------------------------------

# Progress-only injection: no minimum wait, and a cap far above any makespan so
# the injector never fires on time instead of progress.
_SCHEDULE_MAX_DELAY = 1800.0
_schedule_cache: Dict[Path, dict] = {}


def _load_schedule(path: Path) -> dict:
    path = SCRIPT_DIR / path
    if path not in _schedule_cache:
        _schedule_cache[path] = yaml.safe_load(path.read_text())
    return _schedule_cache[path]


def _apply_schedule(config: SimConfig, quiet: bool = False) -> SimConfig:
    """Replace failure/reinspect with the scheduled row for (mission stem, rep)."""
    if config.failure_schedule is None:
        return config
    schedule = _load_schedule(config.failure_schedule)
    rows = schedule['runs'].get(config.mission_file.stem)
    if rows is None:
        raise KeyError(f'{config.mission_file.stem} not in {config.failure_schedule}')
    row = next((r for r in rows if int(r['rep']) == config.rep), None)
    if row is None:
        raise KeyError(f'rep {config.rep} of {config.mission_file.stem} not in '
                       f'{config.failure_schedule} (has {len(rows)} reps)')
    failure = [
        {'drone': f['drone'], 'at_progress': float(f['at_progress']),
         'delay': 0.0, 'max_delay': _SCHEDULE_MAX_DELAY}
        for f in row.get('failure') or []
    ]
    reinspect = [
        {'at_progress': float(r['at_progress']), 'waypoint': r['waypoint'],
         'xyz': r.get('xyz'), 'delay': 0.0, 'lookback': int(r.get('lookback', 3))}
        for r in row.get('reinspect') or []
    ]
    if not quiet:
        print(f'  [schedule] {config.mission_file.stem} rep {config.rep}: '
              f'{failure or "no drone failure"}  {reinspect or "no panel anomaly"}', flush=True)
    return replace(config, failure=failure or None, reinspect=reinspect or None)


def _resolve_run_events(config: SimConfig) -> SimConfig:
    """Schedule first, then resolve any remaining 'random' fields (legacy entries)."""
    config = _apply_schedule(config)
    raw_drones = _drones_from_payload(_parse_mission_yaml(SCRIPT_DIR / config.mission_file))
    config = replace(config, failure=_resolve_random_drone(config.failure, raw_drones))
    config = replace(config, failure=_resolve_random_delay(config.failure, 'failure'))
    config = replace(config, failure=_resolve_random_progress(config.failure, 'failure'))
    config = replace(config, reinspect=_resolve_random_delay(config.reinspect, 'reinspect'))
    config = replace(config, reinspect=_resolve_random_progress(config.reinspect, 'reinspect'))
    return config


def _write_events(run_dir: Path, config: SimConfig) -> None:
    """Record the concrete events of this run next to its results (for pairing)."""
    (run_dir / 'events.yaml').write_text(yaml.dump({
        'mode': config.mode, 'rep': config.rep,
        'mission': config.mission_file.stem,
        'failure_schedule': str(config.failure_schedule) if config.failure_schedule else None,
        'failure': config.failure or [], 'reinspect': config.reinspect or [],
    }, default_flow_style=None, sort_keys=False))


# ---------------------------------------------------------------------------
# Decentralized failure injection
# ---------------------------------------------------------------------------

def _query_finished_waypoints(drone_ns: str) -> List[str]:
    """Return wp_* IDs that have a completed goto in drone_ns's KB."""
    result = subprocess.run(
        ['ros2', 'service', 'call', f'/{drone_ns}/kb/query',
         'kb_msgs/srv/Query',
         "{patterns: ['?goto status finished', '?goto to ?p']}"],
        capture_output=True, text=True, timeout=10.0,
    )
    match = re.search(r"json='(.*?)'(?:,\s*error_msg)", result.stdout, re.DOTALL)
    if not match:
        return []
    try:
        bindings = json.loads(match.group(1))
    except json.JSONDecodeError:
        return []
    return [b['p'] for b in bindings if b.get('p', '').startswith('wp_')]


def _launch_failure_injector(failures: List[dict], drones: List[str],
                             mission_file: Optional[Path] = None,
                             reinspect: Optional[List[dict]] = None,
                             world_file: Optional[Path] = None) -> str:
    """Write a JSON config and open failure_injector.py in a tmux window.

    Returns the temp config path so the caller can clean it up later.
    The window is named 'failure_injector' inside the first drone's tmux session,
    which already has the full ROS2 environment sourced.
    """
    import tempfile
    cfg: dict = {'failures': failures, 'drones': drones}
    if mission_file is not None:
        cfg['mission_file'] = str(SCRIPT_DIR / mission_file)
    if reinspect:
        cfg['reinspect'] = reinspect
    if world_file is not None:
        cfg['world_file'] = str(SCRIPT_DIR / world_file)
    tmp = tempfile.NamedTemporaryFile(
        mode='w', suffix='_fi_config.json', delete=False)
    json.dump(cfg, tmp)
    tmp.flush()
    tmp.close()
    cmd = f'python3 {SCRIPT_DIR / "failure_injector.py"} {tmp.name}'
    subprocess.run(
        ['tmux', 'new-window', '-d', '-t', drones[0], '-n', 'failure_injector', cmd],
        cwd=SCRIPT_DIR,
    )
    print(f'  [failure] injector running in tmux {drones[0]}:failure_injector', flush=True)
    return tmp.name


def _stop_failure_injector(drones: List[str], config_path: str) -> None:
    subprocess.run(
        ['tmux', 'kill-window', '-t', f'{drones[0]}:failure_injector'],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    try:
        Path(config_path).unlink(missing_ok=True)
    except Exception:
        pass


def _pick_random_finished_waypoint(drone_names: List[str],
                                   max_retries: int = 3,
                                   retry_interval: float = 5.0) -> Optional[str]:
    """Query all drone KBs for finished panels and return one at random.

    Retries up to max_retries times to handle the case where no panels are
    finished yet at injection time.
    """
    for attempt in range(max_retries):
        finished: List[str] = []
        for ns in drone_names:
            finished.extend(_query_finished_waypoints(ns))
        finished = list(set(finished))
        if finished:
            return random.choice(finished)
        if attempt < max_retries - 1:
            print(f'  [reinspect] no finished panels yet, retrying in {retry_interval:.0f}s '
                  f'(attempt {attempt + 1}/{max_retries})', flush=True)
            time.sleep(retry_interval)
    return None


def _inject_reinspect_kb(waypoint_id: str, drone_names: List[str], delay: float) -> None:
    """Publish panelStatus anomaly for waypoint_id to all drones' KBs after delay seconds.

    If waypoint_id is 'random', picks a panel that has already been inspected
    (finished goto fact present in the KB) at injection time.
    """
    time.sleep(delay)

    if waypoint_id == 'random':
        waypoint_id = _pick_random_finished_waypoint(drone_names)
        if waypoint_id is None:
            print('  [reinspect] WARNING: no finished panels found after retries, skipping',
                  flush=True)
            return
        print(f'  [reinspect] randomly selected finished waypoint: {waypoint_id}', flush=True)

    fact = f'{waypoint_id} panelStatus anomaly'
    for drone_ns in drone_names:
        topic = f'/{drone_ns}/kb/add_fact'
        subprocess.run(
            ['ros2', 'topic', 'pub', '--once', topic, 'std_msgs/msg/String',
             f'{{data: "{fact}"}}'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        )
    print(f'  [reinspect] published "{fact}" to {len(drone_names)} drone KB(s)', flush=True)


# ---------------------------------------------------------------------------
# Stack lifecycle helpers
# ---------------------------------------------------------------------------

def launch_stack(config: SimConfig) -> None:
    import re, shutil
    payload = _effective_payload(config)
    drones  = _drones_from_payload(payload)
    world_file = config.world_file
    if ' ' in str(world_file):
        safe_name = re.sub(r'[^\w\-.]', '_', world_file.name)
        safe_file = world_file.parent / safe_name
        shutil.copy2(world_file, safe_file)
        world_file = safe_file
    cmd = ['bash', 'launch_as2.bash',
           '-w', str(world_file),
           '-n', ','.join(drones)]
    # Pass the auction behavior config override when the mode requires it
    behavior_cfg = _BEHAVIOR_CONFIG.get(config.mode)
    if behavior_cfg:
        cmd += ['-b', behavior_cfg]
    with open(LAUNCH_LOG, 'w') as log:
        subprocess.run(cmd, cwd=SCRIPT_DIR,
                       stdin=subprocess.DEVNULL,
                       stdout=log, stderr=log)


# Every process of a stack launched by this run_experiments.py inherits this marker,
# so stop_stack() can find nodes that outlived their tmux session (a stack stopped
# while still booting leaves orphaned nodes; a stale /drone4 node then joins the
# next run's path-lock peer set and deadlocks it).
STACK_MARKER = f'IC_DCPP_STACK={os.getpid()}'
os.environ['IC_DCPP_STACK'] = str(os.getpid())


def _marked_pids() -> List[int]:
    me, pids = os.getpid(), []
    for d in Path('/proc').iterdir():
        if not d.name.isdigit() or int(d.name) == me:
            continue
        try:
            if STACK_MARKER.encode() in (d / 'environ').read_bytes().split(b'\0'):
                pids.append(int(d.name))
        except OSError:
            pass
    return pids


def _kill_leftovers() -> None:
    for sig, wait in ((signal.SIGINT, 3.0), (signal.SIGKILL, 1.0)):
        pids = _marked_pids()
        if not pids:
            return
        if sig == signal.SIGINT:
            print(f'  [stop] {len(pids)} process(es) outlived the stack, killing', flush=True)
        for pid in pids:
            try:
                os.kill(pid, sig)
            except OSError:
                pass
        time.sleep(wait)


def dump_diagnostics(run_dir: Path, reason: str) -> None:
    """Save what is needed to explain a failed run: launch.log, every tmux pane and the
    stack's processes (the panes die with the next stop_stack(), the log with the next launch)."""
    out = run_dir / 'diagnostics'
    try:
        out.mkdir(parents=True, exist_ok=True)
        (out / 'reason.txt').write_text(f'{reason}\n{time.ctime()}\n')
        if LAUNCH_LOG.exists():
            shutil.copy2(LAUNCH_LOG, out / 'launch.log')
        panes = subprocess.run(['tmux', 'list-panes', '-a', '-F',
                                '#{session_name}:#{window_name}.#{pane_index}'],
                               capture_output=True, text=True, timeout=10).stdout.split()
        with open(out / 'tmux_panes.txt', 'w') as f:
            for pane in panes:
                text = subprocess.run(['tmux', 'capture-pane', '-p', '-J', '-S', '-300', '-t', pane],
                                      capture_output=True, text=True, timeout=10).stdout
                f.write(f'===== {pane}\n{text.rstrip()}\n\n')
        with open(out / 'processes.txt', 'w') as f:
            for pid in _marked_pids():
                try:
                    cmd = (Path('/proc') / str(pid) / 'cmdline').read_bytes().replace(b'\0', b' ')
                    state = (Path('/proc') / str(pid) / 'stat').read_text().split()[2]
                    f.write(f'{pid} {state} {cmd.decode(errors="replace")[:300]}\n')
                except OSError:
                    pass
        print(f'  [diag] saved to {out}', flush=True)
    except Exception as e:
        print(f'  [diag] could not save diagnostics: {e}', flush=True)


def stop_stack() -> None:
    subprocess.run(['bash', 'stop.bash'], cwd=SCRIPT_DIR,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(2)
    _kill_leftovers()


_ros_node = None


def _node():
    """One long-lived rclpy node for readiness checks (None if rclpy is unavailable)."""
    global _ros_node
    try:
        import rclpy
        if _ros_node is None:
            if not rclpy.ok():
                rclpy.init()
            _ros_node = rclpy.create_node('run_experiments_ready_watch')
        return _ros_node
    except Exception:
        return None


def _wait_pose_cli(expected: set, deadline: float) -> bool:
    while time.time() < deadline:
        try:
            result = subprocess.run(['ros2', 'topic', 'list', '--spin-time', '2'],
                                    capture_output=True, text=True, timeout=10)
            if expected.issubset(set(result.stdout.splitlines())):
                return True
        except subprocess.TimeoutExpired:
            pass
        time.sleep(1.0)
    return False


def wait_for_stack(drones: List[str], timeout: float = 40.0) -> bool:
    """Wait until a pose message has been received from every drone, or timeout expires.

    Requires real messages, not just topic names: names of a stack that was just
    killed linger in the DDS graph and would report a stack that is still booting
    as ready. Falls back to polling `ros2 topic list` without rclpy.
    """
    expected = {f'/{d}/self_localization/pose' for d in drones}
    deadline = time.time() + timeout
    node = _node()
    if node is None:
        return _wait_pose_cli(expected, deadline)
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data
    got = set()
    subs = [node.create_subscription(PoseStamped, t, lambda _m, t=t: got.add(t),
                                     qos_profile_sensor_data) for t in expected]
    try:
        while time.time() < deadline and got != expected:
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        for sub in subs:
            node.destroy_subscription(sub)
    return got == expected


# ---------------------------------------------------------------------------
# Bag recording helpers
# ---------------------------------------------------------------------------

def start_bag(bag_dir: Path) -> subprocess.Popen:
    bag_dir.parent.mkdir(parents=True, exist_ok=True)  # parent must exist; rosbag2 creates bag_dir
    proc = subprocess.Popen(
        ['ros2', 'bag', 'record', '--all', '--include-hidden-topics',
         '-o', str(bag_dir)],
        cwd=SCRIPT_DIR,
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    time.sleep(1.5)  # give the recorder time to open the bag
    return proc


def stop_bag(proc: subprocess.Popen) -> None:
    proc.send_signal(signal.SIGINT)
    try:
        proc.wait(timeout=8)
    except subprocess.TimeoutExpired:
        proc.kill()


# ---------------------------------------------------------------------------
# Assume-running helpers (no stack lifecycle, no bag)
# ---------------------------------------------------------------------------

def run_mission_only(config: SimConfig, results_root: Path,
                     timeout: Optional[float] = None) -> int:
    """Send one mission to an already-running stack. No bag, no metrics, no stack lifecycle."""
    run_dir = results_root / config.name
    run_dir.mkdir(parents=True, exist_ok=True)

    config = _resolve_run_events(config)
    _write_events(run_dir, config)

    payload = _effective_payload(config)
    with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False, dir=run_dir) as f:
        yaml.dump(payload, f, default_flow_style=False, allow_unicode=True)
        tmp_path = f.name

    drones = _drones_from_payload(payload)
    if not drones:
        print(f'  [!] could not read uavList from {config.mission_file}', flush=True)
        return 1

    if config.failure:
        failed_drones = [f['drone'] for f in config.failure]
    else:
        fd = _failed_drone_from_payload(payload)
        failed_drones = [fd] if fd else []
    if failed_drones:
        print(f'  [failure] {config.mode} injection for {", ".join(failed_drones)}', flush=True)

    if config.mode in _AUCTION_MODES:
        _write_kb_opts(config, payload)
    fi_config_path = None
    if config.mode in _AUCTION_MODES and (config.failure or config.reinspect):
        fi_config_path = _launch_failure_injector(
            config.failure or [], drones, config.mission_file,
            reinspect=config.reinspect or [], world_file=config.world_file)

    script = 'mission_executor.py' if config.mode == 'centralized' else 'send_mission.py'
    print(f'  [{config.mode}] {config.mission_file.name} via {script} ...', flush=True)
    _phase('mission')
    cmd = ['python3', str(SCRIPT_DIR / script), tmp_path, '--use-sim-time']
    if config.mode == 'centralized':
        cmd += ['--use-powell', '--no-return-cost']
    elif config.mode == 'norecovery':
        cmd += ['--stall-timeout', '20']
    if config.initial_routes:
        cmd += ['--initial-routes', str(config.initial_routes)]
    try:
        rc = subprocess.run(cmd, cwd=SCRIPT_DIR, timeout=timeout).returncode
        if fi_config_path:
            _stop_failure_injector(drones, fi_config_path)
        return rc
    except subprocess.TimeoutExpired:
        if fi_config_path:
            _stop_failure_injector(drones, fi_config_path)
        print(f'  [!] mission timed out after {timeout:.0f}s', flush=True)
        raise MissionTimeoutError(config.name)
    finally:
        _clear_kb_opts()


def reset_simulation(config: SimConfig, stack_wait: float) -> bool:
    """Stop the stack, relaunch with the run's world file, and wait for readiness."""
    payload = _effective_payload(config)
    drones  = _drones_from_payload(payload)
    stop_stack()
    launch_stack(config)
    print(f'  waiting for nodes (up to {stack_wait:.0f}s) ...', flush=True)
    return wait_for_stack(drones, timeout=stack_wait)


# ---------------------------------------------------------------------------
# Single run (full lifecycle: launch → bag → mission → stop → metrics)
# ---------------------------------------------------------------------------

def run_one(config: SimConfig, results_root: Path, stack_wait: float,
           timeout: Optional[float] = None) -> Optional[dict]:
    import re
    safe_name = re.sub(r'[^\w\-.]', '_', config.name)
    run_dir = results_root / safe_name
    run_dir.mkdir(parents=True, exist_ok=True)
    bag_dir = run_dir / 'bag'
    if bag_dir.exists():
        import shutil
        shutil.rmtree(bag_dir)  # rosbag2 won't write into a pre-existing directory

    config = _resolve_run_events(config)
    _write_events(run_dir, config)

    payload = _effective_payload(config)

    drones = _drones_from_payload(payload)
    if not drones:
        print(f'  [!] could not read uavList from {config.mission_file}', flush=True)
        return None

    # failed_drones: prefer explicit shorthand over base YAML's failure_injection
    if config.failure:
        failed_drones = [f['drone'] for f in config.failure]
    else:
        fd = _failed_drone_from_payload(payload)
        failed_drones = [fd] if fd else []
    if failed_drones:
        print(f'  [failure] {config.mode} failure injection for {", ".join(failed_drones)}', flush=True)

    if config.params or config.layer_params:
        print(f'  [params] overrides: {config.params or ""} layer_params: {config.layer_params or ""}', flush=True)

    print(f'  [{config.mode}] launching stack  ({drones}) ...', flush=True)
    _phase('launching')
    launch_stack(config)

    print(f'  waiting for nodes (up to {stack_wait:.0f}s) ...', flush=True)
    ready = wait_for_stack(drones, timeout=stack_wait)
    if not ready:
        print(f'  [!] stack did not become ready after {stack_wait:.0f}s — aborting run', flush=True)
        print(f'  [!] check launch.log for errors (launch_as2.bash may have failed)', flush=True)
        dump_diagnostics(run_dir, f'stack not ready after {stack_wait:.0f}s')
        return None

    print('  recording bag ...', flush=True)
    bag_proc = start_bag(bag_dir)

    tmp_mission = tempfile.NamedTemporaryFile(
        mode='w', suffix='.yaml', delete=False, dir=run_dir
    )
    try:
        yaml.dump(payload, tmp_mission, default_flow_style=False, allow_unicode=True)
        tmp_mission.flush()
        tmp_mission_path = tmp_mission.name
    finally:
        tmp_mission.close()

    if config.mode in _AUCTION_MODES:
        _write_kb_opts(config, payload)
    fi_config_path = None
    if config.mode in _AUCTION_MODES and (config.failure or config.reinspect):
        fi_config_path = _launch_failure_injector(
            config.failure or [], drones, config.mission_file,
            reinspect=config.reinspect or [], world_file=config.world_file)

    script = 'mission_executor.py' if config.mode == 'centralized' else 'send_mission.py'
    print(f'  running mission: {config.mission_file.name} via {script} ...', flush=True)
    _phase('mission')
    cmd = ['python3', str(SCRIPT_DIR / script), tmp_mission_path, '--use-sim-time']
    if config.mode == 'centralized':
        cmd += ['--use-powell', '--no-return-cost']
    elif config.mode == 'norecovery':
        cmd += ['--stall-timeout', '20']
    if config.initial_routes:
        cmd += ['--initial-routes', str(config.initial_routes)]
    timed_out = False
    rc = 0
    try:
        rc = subprocess.run(cmd, cwd=SCRIPT_DIR, timeout=timeout).returncode
        if rc != 0:
            print('  [!] mission script exited with error', flush=True)
    except subprocess.TimeoutExpired:
        timed_out = True
        print(f'  [!] mission timed out after {timeout:.0f}s', flush=True)
        dump_diagnostics(run_dir, f'mission timed out after {timeout:.0f}s')
    finally:
        _clear_kb_opts()

    if fi_config_path:
        _stop_failure_injector(drones, fi_config_path)
    time.sleep(3)  # capture landing in the bag
    stop_bag(bag_proc)
    print('  stopping stack ...', flush=True)
    stop_stack()
    time.sleep(5)  # let rosbag2 flush and close the sqlite file

    if timed_out:
        # bag/stack are already cleaned up above; the caller decides whether to retry
        raise MissionTimeoutError(config.name)
    if rc == 2:
        # send_mission.py: every drone failed, the mission could never complete
        print('  [!] no drone left alive — run discarded', flush=True)
        return None

    # -- metrics ---------------------------------------------------------------
    print('  computing metrics ...', flush=True)
    _phase('metrics')
    metrics = _compute_metrics(bag_dir, drones, run_dir, failed_drones=failed_drones)

    # -- plot ------------------------------------------------------------------
    print('  generating plot ...', flush=True)
    _generate_plot(bag_dir, drones, run_dir / 'trajectory.png')

    return metrics


# ---------------------------------------------------------------------------
# Timeout + retry wrapping / failed-experiments file
# ---------------------------------------------------------------------------

def _config_to_entry(config: SimConfig) -> dict:
    """Serialize a SimConfig back into an experiments.yaml-style run entry."""
    entry = {
        'name': config.name,
        'world_file': str(config.world_file),
        'mission_file': str(config.mission_file),
        'mode': config.mode,
        'times': config.times,
    }
    if config.params:
        entry['params'] = config.params
    if config.layer_params:
        entry['layer_params'] = config.layer_params
    if config.failure_schedule:
        entry['failure_schedule'] = str(config.failure_schedule)
        entry['rep'] = config.rep
    if config.failure:
        entry['failure'] = config.failure
    if config.reinspect:
        entry['reinspect'] = config.reinspect
    return entry


def _record_failed_experiment(path: Path, config: SimConfig) -> None:
    """Append config to a failed-experiments YAML file (same `runs:` schema as experiments.yaml)."""
    data = {'runs': []}
    if path.exists():
        loaded = yaml.safe_load(path.read_text())
        if loaded and loaded.get('runs'):
            data = loaded
    data['runs'].append(_config_to_entry(config))
    path.write_text(yaml.dump(data, default_flow_style=False, sort_keys=False, allow_unicode=True))
    print(f'  [!] recorded failed experiment "{config.name}" to {path}', flush=True)


def run_one_with_retries(config: SimConfig, results_root: Path, stack_wait: float,
                         timeout: Optional[float], max_retries: int,
                         failed_path: Path) -> Optional[dict]:
    """run_one, retrying up to max_retries times on a mission timeout before giving up."""
    attempt = 0
    while True:
        attempt += 1
        try:
            return run_one(config, results_root, stack_wait, timeout=timeout)
        except MissionTimeoutError:
            if attempt > max_retries:
                print(f'  [!] giving up on "{config.name}" after {attempt} attempt(s)', flush=True)
                _record_failed_experiment(failed_path, config)
                return None
            print(f'  [!] retrying "{config.name}" ({attempt}/{max_retries}) ...', flush=True)


def run_mission_only_with_retries(config: SimConfig, results_root: Path, stack_wait: float,
                                  timeout: Optional[float], max_retries: int,
                                  failed_path: Path) -> Optional[int]:
    """run_mission_only, retrying (with a simulation reset) up to max_retries times on timeout."""
    attempt = 0
    while True:
        attempt += 1
        try:
            return run_mission_only(config, results_root, timeout=timeout)
        except MissionTimeoutError:
            if attempt > max_retries:
                print(f'  [!] giving up on "{config.name}" after {attempt} attempt(s)', flush=True)
                _record_failed_experiment(failed_path, config)
                return None
            print(f'  [!] retrying "{config.name}" ({attempt}/{max_retries}) — resetting simulation ...',
                  flush=True)
            if not reset_simulation(config, stack_wait):
                print('  [!] stack did not come back after reset — recording as failed', flush=True)
                _record_failed_experiment(failed_path, config)
                return None


# ---------------------------------------------------------------------------
# Metrics + plot (delegates to existing modules)
# ---------------------------------------------------------------------------

def _load_module(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _compute_metrics(bag_dir: Path, drones: List[str], out_dir: Path,
                     failed_drones: Optional[List[str]] = None) -> dict:
    em = _load_module(SCRIPT_DIR / 'metric_scripts' / 'evaluate_metrics.py', 'evaluate_metrics')
    records = em.read_bag(bag_dir, drones)

    # capture printed report to file
    buf = StringIO()
    _stdout, sys.stdout = sys.stdout, buf
    em.print_report(records, failed_drone=failed_drones)
    sys.stdout = _stdout
    report = buf.getvalue()
    (out_dir / 'metrics.txt').write_text(report)
    print(report, end='')

    # extract scalar summary for comparison table
    lengths = {ns: em.path_length(r.poses) for ns, r in records.items()}
    ttr = em.time_to_reassignment(records, failed_drones) if failed_drones else None
    metrics = {
        'makespan':       em.makespan(records),
        'utilization':    em.capacity_utilization(records, failed_drone=failed_drones or None),
        'fairness':       em.jains_fairness(list(lengths.values())),
        'convergence':    em.auction_convergence(records),
        'path_total':     sum(lengths.values()),
        'n_drones':       len(drones),
        'reassignment':   ttr,
    }
    try:
        cm = _load_module(SCRIPT_DIR / 'metric_scripts' / 'comm_metrics.py', 'comm_metrics')
        comm = cm.comm_metrics(bag_dir, drones)
        (out_dir / 'comm.yaml').write_text(
            yaml.dump(comm, default_flow_style=False, sort_keys=False))
        metrics.update({k: v for k, v in comm.items() if k != 'per_drone'})
    except Exception as e:
        print(f'  [!] comm metrics failed: {e}', flush=True)
    (out_dir / 'metrics.yaml').write_text(
        yaml.dump(metrics, default_flow_style=False, sort_keys=False, allow_unicode=True)
    )
    return metrics


def _generate_plot(bag_dir: Path, drones: List[str], out_path: Path) -> None:
    try:
        pg = _load_module(SCRIPT_DIR / 'metric_scripts' / 'plot_simulation_goto2.py', 'plot_goto2')
        poses, planned_paths, landed = pg.read_bag(bag_dir, drones)
        drone_starts = {
            d: poses[d][0] if poses.get(d) else (0.0, 0.0)
            for d in drones
        }
        pg.plot_results(
            drones=drones,
            poses=poses,
            planned_paths=planned_paths,
            drone_starts=drone_starts,
            arena_half=pg.ARENA_HALF,
            title=out_path.parent.name,
            output=out_path,
            landed=landed,
        )
    except Exception as e:
        print(f'  [!] plot failed: {e}', flush=True)


# ---------------------------------------------------------------------------
# Metrics aggregation (for repeated runs)
# ---------------------------------------------------------------------------

def _aggregate_metrics(metrics_list: List[Optional[dict]]) -> Optional[dict]:
    import numpy as np
    valid = [m for m in metrics_list if m is not None]
    if not valid:
        return None
    agg = {'_aggregated': True, '_n': len(valid), '_n_total': len(metrics_list)}
    for key in valid[0]:
        vals = [m[key] for m in valid if m.get(key) is not None]
        if vals and all(isinstance(v, (int, float)) for v in vals):
            mean = float(np.mean(vals))
            std  = float(np.std(vals, ddof=1)) if len(vals) > 1 else 0.0
            agg[key] = (mean, std)
        else:
            agg[key] = (None, None)
    return agg


def _scalar(val):
    """Return the mean from a (mean, std) tuple, or the value itself."""
    return val[0] if isinstance(val, tuple) else val


def _fmt(val, fmt_str: str) -> str:
    """Format a scalar or (mean, std) tuple as 'value' or 'mean±std'."""
    if val is None:
        return 'N/A'
    if isinstance(val, tuple):
        mean, std = val
        if mean is None:
            return 'N/A'
        return fmt_str.format(mean) + '±' + fmt_str.format(std)
    return fmt_str.format(val)


# ---------------------------------------------------------------------------
# Comparison table
# ---------------------------------------------------------------------------

def print_comparison(results: Dict[str, Optional[dict]]) -> None:
    import numpy as np

    runs = list(results.keys())
    if not runs:
        return

    has_ttr = any(
        m is not None and _scalar(m.get('reassignment')) is not None
        for m in results.values()
    )
    has_agg = any(
        isinstance(m, dict) and m.get('_aggregated')
        for m in results.values()
        if m is not None
    )
    # widen numeric columns when mean±std strings are present
    cw = 16 if has_agg else 10
    uw = 12 if has_agg else 8

    print('\n' + '=' * (25 + 1 + cw + 1 + uw + 1 + cw + 1 + cw + 1 + cw + (1 + cw if has_ttr else 0)))
    print('  Experiment Comparison')
    print('=' * (25 + 1 + cw + 1 + uw + 1 + cw + 1 + cw + 1 + cw + (1 + cw if has_ttr else 0)))
    header = (f"{'Run':<25} {'Makespan':>{cw}} {'Util':>{uw}} {'Fairness':>{cw}}"
              f" {'Path(m)':>{cw}} {'AuctConv':>{cw}}")
    if has_ttr:
        header += f" {'TTReassign':>{cw}}"
    print(header)
    print('-' * len(header))

    for name, m in results.items():
        if m is None:
            print(f'{name:<25}  (all repetitions failed)')
            continue
        label = name
        if m.get('_aggregated'):
            label = f"{name} (n={m['_n']}/{m['_n_total']})"
        ms = _fmt(m.get('makespan'),    '{:.1f}s')
        ut = _fmt(m.get('utilization'), '{:.0%}')
        fa = _fmt(m.get('fairness'),    '{:.3f}')
        pt = _fmt(m.get('path_total'),  '{:.1f}')
        ac = _fmt(m.get('convergence'), '{:.2f}s')
        row = f'{label:<25} {ms:>{cw}} {ut:>{uw}} {fa:>{cw}} {pt:>{cw}} {ac:>{cw}}'
        if has_ttr:
            row += f" {_fmt(m.get('reassignment'), '{:.2f}s'):>{cw}}"
        print(row)

    # Degradation slope: linear fit of utilization vs drone count across runs
    slope_pts = [
        (_scalar(m['n_drones']), _scalar(m['utilization']))
        for m in results.values()
        if m is not None
        and _scalar(m.get('n_drones')) is not None
        and _scalar(m.get('utilization')) is not None
    ]
    unique_counts = len({pt[0] for pt in slope_pts})
    if unique_counts >= 2:
        xs = np.array([pt[0] for pt in slope_pts], dtype=float)
        ys = np.array([pt[1] for pt in slope_pts], dtype=float)
        slope, _ = np.polyfit(xs, ys, 1)
        print(f'\n  Degradation slope    : {slope:+.4f} utilization/drone'
              f'  (shallower → more resilient)')
    print()


# ---------------------------------------------------------------------------
# Assume-running batch loop
# ---------------------------------------------------------------------------

def _shard(configs: List[SimConfig], k: int, n: int) -> List[SimConfig]:
    """Expand reps into single runs (same names as the batch loop) and keep run j iff j % n == k.

    Runs are interleaved, so every worker gets a mix of cells, methods and swarm sizes.
    """
    runs = []
    for config in configs:
        if config.times == 1:
            runs.append(config)
        else:
            runs += [replace(config, name=f'{config.name}_r{r + 1}', times=1, rep=config.rep + r)
                     for r in range(config.times)]
    return [c for j, c in enumerate(runs) if j % n == k]


def _status_entries(configs: List[SimConfig]) -> List[dict]:
    """One dashboard entry per run, in execution order (rep names match both loops)."""
    entries = []
    for config in configs:
        try:
            n_drones = len(_drones_from_payload(_effective_payload(config)))
        except Exception:
            n_drones = None
        for r in range(config.times):
            try:
                ev = _apply_schedule(replace(config, rep=config.rep + r), quiet=True)
            except Exception:
                ev = config
            entries.append({
                'name': f'{config.name}_r{r + 1}' if config.times > 1 else config.name,
                'scenario': config.name,
                'method': config.mode,
                'n_drones': n_drones,
                'rep': r + 1,
                'reps': config.times,
                'mission_file': str(config.mission_file),
                'failure': ev.failure,
                'reinspect': ev.reinspect,
                'params': config.params or None,
            })
    return entries


def _run_assume_running(configs: List[SimConfig], total_runs: int,
                        results_root: Path, stack_wait: float,
                        timeout: Optional[float] = None, max_retries: int = 0,
                        failed_path: Optional[Path] = None, tracker=None) -> None:
    """Batch loop for an already-running stack: send missions, reset between runs."""
    print('[run_experiments] assume-running mode: simulation must already be up', flush=True)
    run_idx   = 0
    flat_runs: List[SimConfig] = []
    for config in configs:
        for r in range(config.times):
            label = f'{config.name}_r{r + 1}' if config.times > 1 else config.name
            flat_runs.append(replace(config, name=label, rep=config.rep + r))

    for i, config in enumerate(flat_runs):
        run_idx += 1
        print(f'\n[{run_idx}/{total_runs}] {config.name} — waiting for stack ...', flush=True)

        payload = _effective_payload(config)
        drones  = _drones_from_payload(payload)
        if not drones:
            print(f'  [!] could not read uavList from {config.mission_file}', flush=True)
            continue

        if tracker:
            tracker.start(i)
        if not wait_for_stack(drones, timeout=stack_wait):
            print('  [!] stack not ready — skipping this run', flush=True)
            if tracker:
                tracker.finish(i, ok=False, error='stack not ready')
            continue

        rc = run_mission_only_with_retries(
            config, results_root, stack_wait, timeout, max_retries, failed_path
        )
        if rc is not None and rc != 0:
            print(f'  [!] mission exited with code {rc}', flush=True)
        if tracker:
            tracker.finish(i, ok=(rc == 0),
                           error=None if rc == 0 else ('timeout' if rc is None else f'exit code {rc}'))

        is_last = (i == len(flat_runs) - 1)
        if not is_last:
            print('  resetting simulation ...', flush=True)
            if not reset_simulation(config, stack_wait):
                print('  [!] stack did not come back after reset — stopping batch', flush=True)
                return

    print('\n[run_experiments] all runs complete — simulation still running', flush=True)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    parser = argparse.ArgumentParser(description='Batch simulation runner')
    parser.add_argument('--config', type=Path, default=DEFAULT_CONFIG_FILE,
                        help=f'YAML file with simulation configs (default: {DEFAULT_CONFIG_FILE.name})')
    parser.add_argument('--results-dir', type=Path, default=SCRIPT_DIR / 'results',
                        help='Root directory for all run outputs (default: results/)')
    parser.add_argument('--stack-wait', type=float, default=120.0,
                        help='Seconds to wait for the AS2 stack to become ready (default: 120; 5 drones need ~65 s)')
    parser.add_argument('--assume-running', action='store_true',
                        help='Skip initial stack launch; send missions to the already-running '
                             'stack and reset (stop+relaunch) between runs')
    parser.add_argument('--timeout', type=float, default=None,
                        help='Per-experiment mission timeout in seconds (default: no timeout)')
    parser.add_argument('--max-retries', type=int, default=0,
                        help='Retries per experiment after a timeout before giving up and moving '
                             'on to the next experiment (default: 0)')
    parser.add_argument('--failed-experiments-file', type=Path,
                        default=SCRIPT_DIR / 'failed_experiments.yaml',
                        help='Where to append experiments that exhausted retries, in the same '
                             '`runs:` schema as experiments.yaml so it can be passed back via '
                             '--config to relaunch them (default: failed_experiments.yaml)')
    parser.add_argument('--skip-done', action='store_true',
                        help='Skip runs whose <results-dir>/<run>/metrics.yaml already exists '
                             '(resume an interrupted campaign)')
    parser.add_argument('--shard', default=None, metavar='K/N',
                        help='Run only every N-th run starting at K (0-based), for parallel '
                             'workers; see run_parallel.bash')
    args = parser.parse_args()

    if not args.config.exists():
        print(f'[run_experiments] config file not found: {args.config}')
        print(f'[run_experiments] create it following the structure in experiments.yaml.example')
        sys.exit(1)

    configs = load_configs(args.config)
    if not configs:
        print(f'[run_experiments] no runs defined in {args.config}')
        sys.exit(1)

    status_config = args.config
    if args.skip_done:
        all_runs = _shard(configs, 0, 1)
        configs = [c for c in all_runs if not (args.results_dir / c.name / 'metrics.yaml').exists()]
        print(f'[run_experiments] --skip-done: {len(all_runs) - len(configs)} run(s) already have '
              f'metrics, {len(configs)} left')
        if not configs:
            sys.exit(0)
    if args.shard:
        k, n = (int(x) for x in args.shard.split('/'))
        configs = _shard(configs, k, n)
        tag = f'_w{k}'
        status_config = args.config.with_name(f'{args.config.stem}{tag}{args.config.suffix}')
        args.results_name = f'results{tag}.yaml'
        args.failed_experiments_file = args.failed_experiments_file.with_name(
            f'{args.failed_experiments_file.stem}{tag}{args.failed_experiments_file.suffix}')

    total_runs = sum(c.times for c in configs)
    print(f'[run_experiments] loaded {len(configs)} experiment(s), {total_runs} total run(s) from {args.config.name}')

    tracker = None
    if run_status is not None:
        tracker = run_status.open_campaign(
            args.results_dir, status_config, _status_entries(configs),
            mode='assume-running' if args.assume_running else 'full')
    try:
        _run_batch(args, configs, total_runs, tracker)
    except BaseException as e:
        if tracker:
            tracker.close('interrupted' if isinstance(e, KeyboardInterrupt) else f'crashed: {e}')
        raise
    if tracker:
        tracker.close('finished')


def _run_batch(args, configs: List[SimConfig], total_runs: int, tracker) -> None:
    if args.assume_running:
        _run_assume_running(configs, total_runs, args.results_dir, args.stack_wait,
                           args.timeout, args.max_retries, args.failed_experiments_file,
                           tracker)
        return

    def _tracked(idx: int, run_config: SimConfig) -> Optional[dict]:
        if tracker:
            tracker.start(idx)
        metrics = run_one_with_retries(
            run_config, args.results_dir, args.stack_wait,
            args.timeout, args.max_retries, args.failed_experiments_file
        )
        if tracker:
            tracker.finish(idx, ok=metrics is not None, metrics=metrics,
                           error=None if metrics is not None else 'no metrics (stack/timeout)')
        return metrics

    results = {}
    run_idx = 0
    for i, config in enumerate(configs):
        if config.times == 1:
            run_idx += 1
            print(f'\n[{run_idx}/{total_runs}] experiment: {config.name}')
            stop_stack()
            results[config.name] = _tracked(run_idx - 1, config)
        else:
            rep_metrics = []
            for r in range(config.times):
                run_idx += 1
                rep_name = f'{config.name}_r{r + 1}'
                print(f'\n[{run_idx}/{total_runs}] experiment: {config.name}  (rep {r + 1}/{config.times} → {rep_name})')
                stop_stack()
                rep_config = replace(config, name=rep_name, times=1, rep=config.rep + r)
                rep_metrics.append(_tracked(run_idx - 1, rep_config))
            results[config.name] = _aggregate_metrics(rep_metrics)

    print_comparison(results)

    results_path = args.results_dir / getattr(args, 'results_name', 'results.yaml')
    args.results_dir.mkdir(parents=True, exist_ok=True)

    def _serialisable(v):
        if isinstance(v, tuple):
            return list(v)
        if isinstance(v, dict):
            return {k: _serialisable(w) for k, w in v.items()}
        return v

    yaml_results = {name: _serialisable(m) for name, m in results.items()}
    results_path.write_text(
        yaml.dump(yaml_results, default_flow_style=False, sort_keys=False, allow_unicode=True)
    )
    print(f'\n[run_experiments] results saved to {results_path}', flush=True)


if __name__ == '__main__':
    main()
