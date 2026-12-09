#!/usr/bin/env python3
"""
Compute utilization-over-time curves from rosbags in results/.

For each bag: finds the first timestamp each unique waypoint was visited by any
drone, then builds a cumulative step function from 0→1 over mission time.

Outputs a self-contained HTML file with an interactive multi-panel chart.

Usage:
    python3 plot_utilization.py [--output FILE] [--results DIR]
"""

import argparse
import json
import re
import sys
import yaml
from pathlib import Path

import numpy as np

# ---------------------------------------------------------------------------
# Paths & constants
# ---------------------------------------------------------------------------

SCRIPT_DIR = Path(__file__).parent
PROJECT_DIR = SCRIPT_DIR.parent
RESULTS_ROOT = PROJECT_DIR / 'results' / 'used'
DEFAULT_OUTPUT = PROJECT_DIR / 'utilization_curves.html'

SKIP_SUFFIXES = ('_old_null',)

CATEGORY_LABELS = {
    'run_0_failures':           'No Failure',
    'run_1_drone_failure':      '1 Drone Failure',
    'run_drone_panel_failure':  'Drone + Panel Failure',
    'run_multi_drone_failure':  'Multi-Drone Failure',
    'run_multi_panel_failure':  'Multi-Panel Failure',
    # 3-area variants
    '3_areas_no_failure':       'No Failure (3 areas)',
    '3_area_drone_failure':     '1 Drone Failure (3 areas)',
    '3_area_drone_panel_failure': 'Drone + Panel Failure (3 areas)',
    '3_areas_multi_drone_failure': 'Multi-Drone Failure (3 areas)',
    '3_area_multi_panel_failure':  'Multi-Panel Failure (3 areas)',
}

# CBBA result directories → canonical category key (so CBBA runs appear in the
# same charts as other modes).  Mode is implied by the directory name here, not
# by the run name, so these need a mode_override during collection.
_CBBA_GROUP_MAP: dict[str, str] = {
    '1_area_cbba_no_failure':             'run_0_failures',
    '1_area_cbba_drone_failure':          'run_1_drone_failure',
    '1_area_cbba_drone_panel_failure':    'run_drone_panel_failure',
    '1_area_cbba_multi_drone_failure':    'run_multi_drone_failure',
    '1_area_cbba_panel_failure_reauction':'run_multi_panel_failure',
}

# Baseline groups (one per area-count configuration)
_BASELINE_GROUPS = {'run_0_failures', '3_areas_no_failure'}

# Groups that have failure injections (excludes all baselines)
_FAILURE_GROUPS = {k for k in CATEGORY_LABELS if k not in _BASELINE_GROUPS}

# Area count tag per group
_GROUP_AREAS = {
    'run_0_failures': 1, 'run_1_drone_failure': 1,
    'run_drone_panel_failure': 1, 'run_multi_drone_failure': 1,
    'run_multi_panel_failure': 1,
    '3_areas_no_failure': 3, '3_area_drone_failure': 3,
    '3_area_drone_panel_failure': 3, '3_areas_multi_drone_failure': 3,
    '3_area_multi_panel_failure': 3,
}


# ---------------------------------------------------------------------------
# Metadata parsing
# ---------------------------------------------------------------------------

def parse_meta(run_group: str, run_name: str,
               mode_override: str | None = None,
               source_group: str | None = None) -> dict | None:
    """
    Parse metadata from a run directory name.

    mode_override: when set (e.g. 'decentralized_cbba') the run-name regex is
    skipped and this mode is used directly.  Required for CBBA runs whose run
    names carry no mode token.
    source_group:  the actual directory name on disk (may differ from run_group
    when CBBA dirs are remapped to canonical category keys).
    """
    if any(run_name.endswith(s) for s in SKIP_SUFFIXES):
        return None
    count_m = re.search(r'count(\d+)', run_name)
    rep_m   = re.search(r'_r(\d+)(?:_|$)', run_name)
    if count_m is None:
        return None
    if mode_override is not None:
        mode = mode_override
    else:
        # Test centralized_powell before centralized (longer match wins)
        if re.search(r'_centralized_powell(?:_|$)', run_name):
            mode = 'centralized_powell'
        elif re.search(r'_centralized(?:_|$)', run_name):
            mode = 'centralized'
        elif re.search(r'_decentralized(?:_|$)', run_name):
            mode = 'decentralized'
        else:
            return None
    return {
        'group':        run_group,
        'source_group': source_group if source_group is not None else run_group,
        'name':         run_name,
        'count':        int(count_m.group(1)),
        'mode':         mode,
        'rep':          int(rep_m.group(1)) if rep_m else 0,
        'areas':        _GROUP_AREAS.get(run_group, 1),
    }


# ---------------------------------------------------------------------------
# Curve computation
# ---------------------------------------------------------------------------

def utilization_over_time(records: dict) -> tuple[list, int]:
    """
    Returns (steps, n_assigned) where steps is a list of [t_seconds, fraction]
    pairs forming the cumulative utilization step function, and n_assigned is
    the total unique waypoint count.

    t_seconds=0 is the first drone pose in the bag.
    """
    from evaluate_metrics import VISIT_THRESHOLD

    # Gather unique waypoints → set of drone namespaces that had them assigned
    by_key: dict = {}
    for ns, r in records.items():
        for key, (_t, xyz) in r.wp_assigned.items():
            if key not in by_key:
                by_key[key] = (xyz, set())
            by_key[key][1].add(ns)

    n_assigned = len(by_key)
    if n_assigned == 0:
        return [], 0

    starts = [r.poses[0][0] for r in records.values() if r.poses]
    if not starts:
        return [], n_assigned
    t0 = min(starts)

    thresh2 = VISIT_THRESHOLD ** 2

    visit_times: list[float] = []
    for (wx, wy), (xyz, namespaces) in by_key.items():
        # Any drone's poses, as the run itself counts coverage (send_mission.py): a
        # waypoint re-allocated after the plan was recorded (e.g. by a re-auction) is
        # flown by a drone whose plan never listed it.
        pool = sorted(
            (p[0], p[1], p[2])
            for r in records.values()
            for p in r.poses
        )
        for t, x, y in pool:
            if (x - wx) ** 2 + (y - wy) ** 2 <= thresh2:
                visit_times.append(t - t0)
                break

    visit_times.sort()
    n_visited = len(visit_times)

    steps: list[list] = [[0.0, 0.0]]
    for i, t in enumerate(visit_times):
        steps.append([round(t, 2), round((i + 1) / n_assigned, 4)])

    # Extend to makespan so all curves reach the same right edge
    ends = [r.poses[-1][0] for r in records.values() if r.poses]
    if ends:
        makespan = round(max(ends) - t0, 2)
        steps.append([makespan, round(n_visited / n_assigned, 4)])

    return steps, n_assigned


# ---------------------------------------------------------------------------
# Bag scanning
# ---------------------------------------------------------------------------

def process_run(run_group_dir: Path, run_dir: Path,
                canonical_group: str | None = None,
                mode_override: str | None = None) -> dict | None:
    effective_group = canonical_group if canonical_group is not None else run_group_dir.name
    meta = parse_meta(effective_group, run_dir.name,
                      mode_override=mode_override,
                      source_group=run_group_dir.name)
    if meta is None:
        return None

    bag_path = run_dir / 'bag'
    if not bag_path.is_dir():
        return None

    spec_files = list(run_dir.glob('tmp*.yaml'))
    if not spec_files:
        return None

    try:
        spec = yaml.safe_load(spec_files[0].read_text())
        drones = spec.get('uavList', ['drone0'])
    except Exception:
        drones = ['drone0']

    try:
        from evaluate_metrics import read_bag
        records = read_bag(bag_path, drones)
        steps, n_wps = utilization_over_time(records)
        if not steps or n_wps == 0:
            print(f'  [skip] {run_dir.name}: no waypoints found', file=sys.stderr)
            return None
        meta['steps'] = steps
        meta['n_wps'] = n_wps
        return meta
    except Exception as e:
        print(f'  [skip] {run_dir.name}: {e}', file=sys.stderr)
        return None


def collect_all_runs(results_root: Path) -> list[dict]:
    curves = []
    for grp_dir in sorted(results_root.iterdir()):
        if not grp_dir.is_dir():
            continue
        grp_name = grp_dir.name
        if grp_name in _CBBA_GROUP_MAP:
            canonical_grp = _CBBA_GROUP_MAP[grp_name]
            mode_override = 'decentralized_cbba'
        elif grp_name in CATEGORY_LABELS:
            canonical_grp = grp_name
            mode_override = None
        else:
            continue
        runs = sorted(d for d in grp_dir.iterdir() if d.is_dir())
        n = len(runs)
        for i, run_dir in enumerate(runs):
            label = f'[{grp_name}] {i+1}/{n} {run_dir.name}'
            print(f'  reading {label}', flush=True)
            result = process_run(grp_dir, run_dir,
                                 canonical_group=canonical_grp,
                                 mode_override=mode_override)
            if result:
                curves.append(result)
    return curves


# ---------------------------------------------------------------------------
# HTML generation
# ---------------------------------------------------------------------------

HTML_TEMPLATE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Utilization Over Time</title>
<style>
/* ── tokens ────────────────────────────────────────────────── */
:root {
  --surface-1:      #fcfcfb;
  --surface-2:      #f9f9f7;
  --text-primary:   #0b0b0b;
  --text-secondary: #52514e;
  --text-muted:     #898781;
  --gridline:       #e1e0d9;
  --baseline:       #c3c2b7;
  --border:         rgba(11,11,11,0.10);

  --s-cent:    #007a7a;   /* teal   — centralized        */
  --s-powell:  #6b2fa0;   /* violet — centralized+powell */
  --s-decent:  #c8900a;   /* gold   — decentralized      */
  --s-cbba:    #8e44ad;   /* purple — decentralized CBBA */
  --s-cent-a:   rgba(0,122,122,0.18);
  --s-powell-a: rgba(107,47,160,0.15);
  --s-decent-a: rgba(200,144,10,0.18);
  --s-cbba-a:   rgba(142,68,173,0.16);
}
@media (prefers-color-scheme: dark) {
  :root {
    --surface-1:      #1a1a19;
    --surface-2:      #0d0d0d;
    --text-primary:   #ffffff;
    --text-secondary: #c3c2b7;
    --text-muted:     #898781;
    --gridline:       #2c2c2a;
    --baseline:       #383835;
    --border:         rgba(255,255,255,0.10);
    --s-cent:    #00b3b3;
    --s-powell:  #b07aff;
    --s-decent:  #f0b429;
    --s-cbba:    #c47fe8;
    --s-cent-a:   rgba(0,179,179,0.14);
    --s-powell-a: rgba(176,122,255,0.14);
    --s-decent-a: rgba(240,180,41,0.14);
    --s-cbba-a:   rgba(196,127,232,0.16);
  }
}
:root[data-theme="dark"]  { color-scheme: dark;  }
:root[data-theme="light"] { color-scheme: light; }
:root[data-theme="dark"]  { --surface-1:#1a1a19;--surface-2:#0d0d0d;--text-primary:#fff;--text-secondary:#c3c2b7;--text-muted:#898781;--gridline:#2c2c2a;--baseline:#383835;--border:rgba(255,255,255,0.10);--s-cent:#00b3b3;--s-powell:#b07aff;--s-decent:#f0b429;--s-cbba:#c47fe8;--s-cent-a:rgba(0,179,179,0.14);--s-powell-a:rgba(176,122,255,0.14);--s-decent-a:rgba(240,180,41,0.14);--s-cbba-a:rgba(196,127,232,0.16); }
:root[data-theme="light"] { --surface-1:#fcfcfb;--surface-2:#f9f9f7;--text-primary:#0b0b0b;--text-secondary:#52514e;--text-muted:#898781;--gridline:#e1e0d9;--baseline:#c3c2b7;--border:rgba(11,11,11,0.10);--s-cent:#007a7a;--s-powell:#6b2fa0;--s-decent:#c8900a;--s-cbba:#8e44ad;--s-cent-a:rgba(0,122,122,0.18);--s-powell-a:rgba(107,47,160,0.15);--s-decent-a:rgba(200,144,10,0.18);--s-cbba-a:rgba(142,68,173,0.16); }

/* ── reset & base ───────────────────────────────────────────── */
*,*::before,*::after { box-sizing: border-box; margin: 0; padding: 0; }
body { background: var(--surface-2); color: var(--text-primary);
       font: 14px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif;
       padding: 24px 20px 48px; }

/* ── layout ─────────────────────────────────────────────────── */
.page-header { max-width: 960px; margin: 0 auto 20px; display: flex; align-items: baseline; gap: 12px; }
.page-title  { font-size: 18px; font-weight: 600; color: var(--text-primary); }
.theme-btn   { margin-left: auto; padding: 4px 12px; border: 1px solid var(--border);
               border-radius: 4px; background: var(--surface-1); color: var(--text-secondary);
               cursor: pointer; font-size: 12px; }

.controls    { max-width: 960px; margin: 0 auto 20px; display: flex; align-items: center; gap: 8px; flex-wrap: wrap; }
.ctrl-label  { font-size: 12px; color: var(--text-muted); margin-right: 2px; }
.chip        { padding: 4px 12px; border-radius: 20px; border: 1px solid var(--border);
               background: var(--surface-1); color: var(--text-secondary);
               cursor: pointer; font-size: 12px; user-select: none; }
.chip.active { background: var(--s-cent); color: #fff; border-color: transparent; }
.chip-sep    { width: 1px; height: 20px; background: var(--border); margin: 0 4px; }

.charts-col { max-width: 960px; margin: 0 auto; display: flex; flex-direction: column; gap: 24px; }

.chart-card  { background: var(--surface-1); border-radius: 8px;
               border: 1px solid var(--border); padding: 20px 24px 16px; position: relative; }
.chart-title { font-size: 13px; font-weight: 600; color: var(--text-primary); margin-bottom: 16px; }

svg.chart    { display: block; width: 100%; overflow: visible; }

/* ── legend ─────────────────────────────────────────────────── */
.legend { display: flex; gap: 20px; margin-top: 10px; }
.legend-item { display: flex; align-items: center; gap: 6px; font-size: 12px; color: var(--text-secondary); }
.legend-swatch { width: 24px; height: 3px; border-radius: 2px; }

/* ── tooltip ────────────────────────────────────────────────── */
#tooltip { position: fixed; pointer-events: none; display: none;
           background: var(--surface-1); border: 1px solid var(--border);
           border-radius: 6px; padding: 8px 12px; font-size: 12px;
           color: var(--text-primary); box-shadow: 0 4px 16px rgba(0,0,0,.12);
           z-index: 100; line-height: 1.6; }
#tooltip .tt-title { font-weight: 600; margin-bottom: 4px; }

/* ── table view (accessibility) ─────────────────────────────── */
.table-toggle { font-size: 11px; color: var(--text-muted); cursor: pointer; margin-top: 8px; display: inline-block; }
.data-table   { width: 100%; border-collapse: collapse; font-size: 11px; margin-top: 8px; display: none; }
.data-table th, .data-table td { border: 1px solid var(--gridline); padding: 4px 8px; text-align: right; }
.data-table th { color: var(--text-muted); font-weight: 500; background: var(--surface-2); }
.data-table td:first-child, .data-table th:first-child { text-align: left; }
</style>
</head>
<body>

<div class="page-header">
  <span class="page-title">Inspection Progress Over Time</span>
  <button class="theme-btn" onclick="toggleTheme()">Toggle theme</button>
</div>

<div class="controls">
  <span class="ctrl-label">Drones:</span>
  <div id="count-chips"></div>
</div>

<div class="charts-col" id="charts"></div>

<div id="tooltip"></div>

<script>
// ── embedded data ───────────────────────────────────────────────────────────
const DATA = __DATA__;

// ── category config ─────────────────────────────────────────────────────────
const CATS = [
  { key: 'run_0_failures',          label: 'No Failure'            },
  { key: 'run_1_drone_failure',     label: '1 Drone Failure'       },
  { key: 'run_drone_panel_failure', label: 'Drone + Panel Failure' },
  { key: 'run_multi_drone_failure', label: 'Multi-Drone Failure'   },
  { key: 'run_multi_panel_failure', label: 'Multi-Panel Failure'   },
];
const MODE_COLOR   = { centralized: 'var(--s-cent)', centralized_powell: 'var(--s-powell)', decentralized: 'var(--s-decent)', decentralized_cbba: 'var(--s-cbba)' };
const MODE_COLOR_A = { centralized: 'var(--s-cent-a)', centralized_powell: 'var(--s-powell-a)', decentralized: 'var(--s-decent-a)', decentralized_cbba: 'var(--s-cbba-a)' };
const MODE_LABEL   = { centralized: 'Hybrid (legacy)', centralized_powell: 'Hybrid', decentralized: 'Ours (PA)', decentralized_cbba: 'Ours (CBBA)' };
const MODE_SWATCH  = { centralized: '#6b2fa0', centralized_powell: '#007a7a', decentralized: '#c8900a', decentralized_cbba: '#8e44ad' };
const ACTIVE_MODES = __ACTIVE_MODES__;

// ── state ───────────────────────────────────────────────────────────────────
let activeCount = 'all';

// ── chip controls ────────────────────────────────────────────────────────────
function buildChips() {
  const counts = [...new Set(DATA.map(d => d.count))].sort((a,b) => a-b);
  const el = document.getElementById('count-chips');
  el.innerHTML = '';
  const makeChip = (val, label) => {
    const c = document.createElement('span');
    c.className = 'chip' + (activeCount === val ? ' active' : '');
    c.textContent = label;
    c.onclick = () => { activeCount = val; buildChips(); render(); };
    el.appendChild(c);
  };
  makeChip('all', 'All');
  counts.forEach(n => makeChip(n, n + ' drone' + (n > 1 ? 's' : '')));
}

// ── theme ────────────────────────────────────────────────────────────────────
function toggleTheme() {
  const r = document.documentElement;
  const cur = r.getAttribute('data-theme');
  r.setAttribute('data-theme', cur === 'dark' ? 'light' : 'dark');
}

// ── chart geometry ────────────────────────────────────────────────────────────
const PAD = { top: 10, right: 16, bottom: 36, left: 48 };
const SVG_H = 200; // inner height of SVG (total height = SVG_H + PAD)

function chartW(svg) {
  return svg.getBoundingClientRect().width - PAD.left - PAD.right;
}

// ── compute mean step curve ───────────────────────────────────────────────────
function meanCurve(curves, xMax) {
  if (!curves.length) return [];
  // Sample at 200 points across [0, xMax]
  const N = 200;
  const xs = Array.from({length: N}, (_, i) => i / (N-1) * xMax);
  const ys = xs.map(x => {
    const vals = curves.map(steps => {
      // Step-function: find last step where t <= x
      let v = 0;
      for (const [t, u] of steps) if (t <= x) v = u; else break;
      return v;
    });
    return vals.reduce((a,b)=>a+b,0) / vals.length;
  });
  return xs.map((x, i) => [x, ys[i]]);
}

// ── SVG helpers ──────────────────────────────────────────────────────────────
function svgEl(tag, attrs, parent) {
  const el = document.createElementNS('http://www.w3.org/2000/svg', tag);
  for (const [k,v] of Object.entries(attrs)) el.setAttribute(k, v);
  if (parent) parent.appendChild(el);
  return el;
}

function stepsToPath(steps, scaleX, scaleY, w, h) {
  if (!steps.length) return '';
  let d = `M ${scaleX(steps[0][0])} ${scaleY(steps[0][1])}`;
  for (let i = 1; i < steps.length; i++) {
    const [t, u] = steps[i];
    const [prevT] = steps[i-1];
    // Step: go right first (horizontal) then up (vertical)
    d += ` H ${scaleX(t)} V ${scaleY(u)}`;
  }
  return d;
}

// ── render a single chart card ────────────────────────────────────────────────
function renderCard(cat, filtered) {
  const card = document.createElement('div');
  card.className = 'chart-card';
  card.innerHTML = `<div class="chart-title">${cat.label}</div>`;

  const modes = ACTIVE_MODES;
  const byCurves = {};
  modes.forEach(m => {
    byCurves[m] = filtered
      .filter(d => d.group === cat.key && d.mode === m)
      .map(d => d.steps);
  });

  const allSteps = Object.values(byCurves).flat();
  if (!allSteps.length) {
    card.innerHTML += `<p style="color:var(--text-muted);font-size:12px">No data for this selection.</p>`;
    return card;
  }

  const xMax = Math.max(...allSteps.map(s => s[s.length-1][0]));

  const svgW = 880; // viewBox width; auto-scales with CSS
  const totalH = SVG_H + PAD.top + PAD.bottom;

  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('class', 'chart');
  svg.setAttribute('viewBox', `0 0 ${svgW} ${totalH}`);
  svg.setAttribute('role', 'img');
  svg.setAttribute('aria-label', cat.label + ' utilization over time');
  card.appendChild(svg);

  const g = svgEl('g', { transform: `translate(${PAD.left},${PAD.top})` }, svg);
  const W = svgW - PAD.left - PAD.right;
  const H = SVG_H;

  const sx = t => (t / xMax) * W;
  const sy = u => H - u * H;

  // Gridlines (y = 0.25, 0.5, 0.75, 1.0)
  const grpGrid = svgEl('g', { class: 'grid' }, g);
  [0, 0.25, 0.5, 0.75, 1.0].forEach(u => {
    svgEl('line', { x1: 0, x2: W, y1: sy(u), y2: sy(u),
      stroke: 'var(--gridline)', 'stroke-width': '1' }, grpGrid);
    svgEl('text', {
      x: -6, y: sy(u), 'text-anchor': 'end', 'dominant-baseline': 'middle',
      fill: 'var(--text-muted)', 'font-size': '10',
    }, grpGrid).textContent = (u * 100) + '%';
  });

  // X axis ticks
  const nTicks = Math.min(8, Math.floor(xMax / 30));
  const tickStep = Math.ceil(xMax / nTicks / 10) * 10;
  for (let t = 0; t <= xMax; t += tickStep) {
    const x = sx(t);
    svgEl('line', { x1: x, x2: x, y1: H, y2: H+4,
      stroke: 'var(--baseline)', 'stroke-width': '1' }, g);
    svgEl('text', {
      x, y: H+14, 'text-anchor': 'middle',
      fill: 'var(--text-muted)', 'font-size': '10',
    }, g).textContent = t + 's';
  }

  // Axes baseline
  svgEl('line', { x1:0, x2:W, y1:H, y2:H, stroke:'var(--baseline)', 'stroke-width':'1' }, g);
  svgEl('line', { x1:0, x2:0, y1:0, y2:H, stroke:'var(--baseline)', 'stroke-width':'1' }, g);

  // Axis labels
  svgEl('text', {
    x: W/2, y: H+30, 'text-anchor':'middle',
    fill:'var(--text-muted)', 'font-size':'11',
  }, g).textContent = 'Time (s)';
  const ylbl = svgEl('text', {
    x: -H/2, y: -36, 'text-anchor':'middle',
    fill:'var(--text-muted)', 'font-size':'11',
    transform:'rotate(-90)',
  }, g);
  ylbl.textContent = 'Inspection Progress';

  // Individual run traces + mean per mode
  const meanPaths = {};
  modes.forEach(mode => {
    const curves = byCurves[mode];
    if (!curves.length) return;
    const color = MODE_COLOR[mode];
    const alphaFill = MODE_COLOR_A[mode];

    // Individual runs (thin, semi-transparent)
    curves.forEach(steps => {
      const d = stepsToPath(steps, sx, sy, W, H);
      svgEl('path', {
        d, fill: 'none', stroke: color,
        'stroke-width': '1', opacity: '0.28',
      }, g);
    });

    // Mean line
    const mean = meanCurve(curves, xMax);
    const md = mean.map(([t, u], i) => (i===0 ? `M ${sx(t)} ${sy(u)}` : `L ${sx(t)} ${sy(u)}`)).join(' ');
    const mp = svgEl('path', {
      d: md, fill: 'none', stroke: color,
      'stroke-width': '2.5', 'stroke-linejoin': 'round',
      class: `mean-${mode}`,
    }, g);
    meanPaths[mode] = { mean, sx, sy, color, xMax };
  });

  // Crosshair overlay
  const crossV = svgEl('line', { x1:0, x2:0, y1:0, y2:H,
    stroke:'var(--text-muted)', 'stroke-width':'1',
    'stroke-dasharray':'4 3', opacity:0 }, g);

  const overlay = svgEl('rect', { x:0, y:0, width:W, height:H,
    fill:'transparent', class:'hover-overlay' }, g);
  overlay.style.cursor = 'crosshair';

  const tt = document.getElementById('tooltip');
  overlay.addEventListener('mousemove', e => {
    const rect = svg.getBoundingClientRect();
    const scaleFactorX = W / (rect.width - (PAD.left + PAD.right) * rect.width / svgW);
    // Map client x→data x
    const relX = e.clientX - rect.left - PAD.left * rect.width / svgW;
    const dataX = relX / (rect.width * W / svgW) * xMax;
    if (dataX < 0 || dataX > xMax) { tt.style.display='none'; crossV.setAttribute('opacity',0); return; }

    crossV.setAttribute('x1', sx(dataX)); crossV.setAttribute('x2', sx(dataX));
    crossV.setAttribute('opacity', 0.6);

    let html = `<div class="tt-title">${cat.label} — t = ${dataX.toFixed(0)}s</div>`;
    modes.forEach(mode => {
      const mp = meanPaths[mode];
      if (!mp) return;
      // Interpolate mean at dataX
      const pts = mp.mean;
      let u = 0;
      for (const [t, v] of pts) if (t <= dataX) u = v; else break;
      const dot = `<span style="display:inline-block;width:8px;height:8px;border-radius:50%;background:${mp.color};margin-right:5px;vertical-align:middle"></span>`;
      const ttLabel = MODE_LABEL[mode] || mode;
      html += `${dot}${ttLabel}: <b>${(u*100).toFixed(1)}%</b><br>`;
    });
    tt.innerHTML = html;
    tt.style.display = 'block';
    tt.style.left = (e.clientX + 14) + 'px';
    tt.style.top  = (e.clientY - 20) + 'px';
  });
  overlay.addEventListener('mouseleave', () => {
    tt.style.display='none';
    crossV.setAttribute('opacity', 0);
  });

  // Legend
  const leg = document.createElement('div');
  leg.className = 'legend';
  modes.forEach(mode => {
    if (!byCurves[mode].length) return;
    const item = document.createElement('div');
    item.className = 'legend-item';
    item.innerHTML = `<div class="legend-swatch" style="background:${MODE_SWATCH[mode]||'#888'}"></div> ${MODE_LABEL[mode]||mode}`;
    leg.appendChild(item);
  });
  card.appendChild(leg);

  // Table view toggle (accessibility)
  const toggle = document.createElement('span');
  toggle.className = 'table-toggle';
  toggle.textContent = '▸ Show data table';
  const tbl = buildTable(cat, filtered);
  toggle.onclick = () => {
    const shown = tbl.style.display === 'table';
    tbl.style.display = shown ? 'none' : 'table';
    toggle.textContent = (shown ? '▸' : '▾') + ' Show data table';
  };
  card.appendChild(toggle);
  card.appendChild(tbl);

  return card;
}

// ── data table (accessibility) ────────────────────────────────────────────────
function buildTable(cat, filtered) {
  const rows = filtered.filter(d => d.group === cat.key);
  const tbl = document.createElement('table');
  tbl.className = 'data-table';
  tbl.innerHTML = `<thead><tr>
    <th>Run</th><th>Mode</th><th>Count</th><th>Rep</th>
    <th>n_wps</th><th>Final util.</th><th>Makespan (s)</th>
  </tr></thead>`;
  const tbody = document.createElement('tbody');
  rows.forEach(d => {
    const last = d.steps[d.steps.length-1];
    const tr = document.createElement('tr');
    tr.innerHTML = `<td>${d.name}</td><td>${d.mode}</td><td>${d.count}</td><td>${d.rep}</td>
      <td>${d.n_wps}</td><td>${(last[1]*100).toFixed(1)}%</td><td>${last[0].toFixed(1)}</td>`;
    tbody.appendChild(tr);
  });
  tbl.appendChild(tbody);
  return tbl;
}

// ── main render ───────────────────────────────────────────────────────────────
function render() {
  const filtered = activeCount === 'all' ? DATA : DATA.filter(d => d.count === activeCount);
  const container = document.getElementById('charts');
  container.innerHTML = '';
  CATS.forEach(cat => container.appendChild(renderCard(cat, filtered)));
}

// ── init ──────────────────────────────────────────────────────────────────────
buildChips();
render();
</script>
</body>
</html>
"""


def generate_html(curves: list[dict], output: Path,
                  active_modes: list[str] | None = None) -> None:
    if active_modes is None:
        active_modes = list(_MODES)
    data_json   = json.dumps(curves, separators=(',', ':'))
    modes_json  = json.dumps(active_modes)
    html = (HTML_TEMPLATE
            .replace('__DATA__', data_json)
            .replace('__ACTIVE_MODES__', modes_json))
    output.write_text(html, encoding='utf-8')
    print(f'[done] {len(curves)} curves → {output}')


# ---------------------------------------------------------------------------
# JSON cache
# ---------------------------------------------------------------------------

def save_json(curves: list[dict], path: Path) -> None:
    path.write_text(json.dumps(curves, indent=2), encoding='utf-8')
    print(f'[done] curves cached → {path}')


def load_json(path: Path) -> list[dict]:
    return json.loads(path.read_text(encoding='utf-8'))


# ---------------------------------------------------------------------------
# Matplotlib figure export
# ---------------------------------------------------------------------------

# Colors matching the HTML tokens (light-mode values, suitable for print)
_COLORS = {
    'centralized':        '#6b2fa0',   # violet (legacy, not plotted by default)
    'centralized_powell': '#007a7a',   # teal  — shown as "Hybrid"
    'decentralized':      '#c8900a',   # gold
    'decentralized_cbba': '#8e44ad',   # purple — CBBA decentralized
}
_MODES = ['centralized', 'centralized_powell', 'decentralized', 'decentralized_cbba']
_FAILURE_DOT_COLOR = 'grey'      # uniform colour for all failure-injection markers
_MODE_LABELS = {
    'centralized':        'Hybrid (legacy)',
    'centralized_powell': 'Hybrid',
    'decentralized':      'Ours (PA)',
    'decentralized_cbba': 'Ours (CBBA)',
}


def _sample_curves(curves: list[list], x_max: float, n: int = 300) -> tuple:
    """Returns (xs, matrix) where matrix[i] is curve i sampled at xs."""
    xs = np.linspace(0, x_max, n)
    mat = np.zeros((len(curves), n))
    for i, steps in enumerate(curves):
        arr = np.array(steps)
        mat[i] = np.interp(xs, arr[:, 0], arr[:, 1], left=0.0, right=arr[-1, 1])
    return xs, mat


def _mean_curve_mpl(curves: list[list], x_max: float, n: int = 300) -> tuple:
    xs, mat = _sample_curves(curves, x_max, n)
    return xs, mat.mean(axis=0)


def _util_at_time(steps: list, t: float) -> float:
    """Return the utilization value at time t from a step-function list."""
    val = 0.0
    for ts, u in steps:
        if ts <= t:
            val = u
        else:
            break
    return val


# ---------------------------------------------------------------------------
# Failure-time extraction
# ---------------------------------------------------------------------------

def _get_bag_t0(bag_path: Path) -> int:
    """Return the first ground_truth/pose timestamp (nanoseconds) in the bag."""
    import sqlite3
    db = bag_path / 'bag_0.db3'
    con = sqlite3.connect(str(db))
    row = con.execute(
        "SELECT m.timestamp FROM messages m JOIN topics t ON m.topic_id = t.id "
        "WHERE t.name LIKE '%ground_truth/pose' ORDER BY m.timestamp LIMIT 1"
    ).fetchone()
    con.close()
    return row[0] if row else 0


def extract_failure_times(bag_path: Path, t0_ns: int, mode: str) -> list[float]:
    """
    Return sorted list of failure injection times (seconds, relative to t0_ns).

    Mode-specific signals (both architectures send different messages on failure):
      centralized:   MissionUpdate PAUSE (3) after the first EXECUTE — the
                     mission_executor sends PAUSE as its failure-triggered replan.
      decentralized: MissionUpdate STOP (5) after the first EXECUTE (from the
                     kb_handler failure branch), or 'droneStatus failed' KB fact.
    PAUSE (3) is excluded for decentralized because it is also emitted during
    normal auction/replan cycles, producing spurious signals.

    Near-simultaneous events across drones (within 2 s) are collapsed into a
    single injection event.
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

    # Which MissionUpdate action codes count as failure signals per mode.
    # centralized_powell uses the same PAUSE (3) signal as centralized.
    failure_actions = {3} if mode in ('centralized', 'centralized_powell') else {5}

    raw_ns: list[int] = []
    first_execute_ns: int | None = None

    while reader.has_next():
        topic, data, ts = reader.read_next()
        if 'mission_update' in topic:
            try:
                msg = deserialize_message(data, MissionUpdateMsg)
                if msg.action == 0:  # EXECUTE
                    if first_execute_ns is None:
                        first_execute_ns = ts
                elif msg.action in failure_actions and first_execute_ns is not None:
                    raw_ns.append(ts)
            except Exception:
                pass
        elif 'kb/add_fact' in topic and mode in ('decentralized', 'decentralized_cbba'):
            try:
                msg = deserialize_message(data, StringMsg)
                parts = msg.data.split()
                if len(parts) >= 3 and parts[1] == 'droneStatus' and parts[2] == 'failed':
                    raw_ns.append(ts)
            except Exception:
                pass

    if not raw_ns:
        return []

    # Convert to seconds relative to t0, sort, then cluster events within 2 s
    times_s = sorted((t - t0_ns) / 1e9 for t in raw_ns)
    clusters: list[float] = []
    group: list[float] = [times_s[0]]
    for t in times_s[1:]:
        if t - group[0] <= 2.0:
            group.append(t)
        else:
            clusters.append(min(group))
            group = [t]
    clusters.append(min(group))
    return clusters


def enrich_with_failure_times(curves: list[dict], results_root: Path) -> None:
    """Add 'failure_times' (list[float]) to each curve in-place."""
    for c in curves:
        if c['group'] not in _FAILURE_GROUPS:
            c['failure_times'] = []
            continue
        # Use source_group (actual dir name) for path resolution — CBBA dirs are
        # remapped to canonical group keys but their bags live in the original dir.
        bag_dir = results_root / c.get('source_group', c['group']) / c['name'] / 'bag'
        if not bag_dir.is_dir():
            c['failure_times'] = []
            continue
        try:
            t0_ns = _get_bag_t0(bag_dir)
            c['failure_times'] = extract_failure_times(bag_dir, t0_ns, c['mode'])
        except Exception as e:
            print(f'  [warn] failure-time extraction failed for {c["name"]}: {e}', file=sys.stderr)
            c['failure_times'] = []


def generate_figures(curves: list[dict], figures_dir: Path,
                     active_modes: list[str] | None = None,
                     active_modes_3area: list[str] | None = None) -> None:
    modes_1area  = active_modes       if active_modes       is not None else list(_MODES)
    modes_3area  = active_modes_3area if active_modes_3area is not None else modes_1area

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import matplotlib.ticker as mticker

    figures_dir.mkdir(parents=True, exist_ok=True)

    plt.rcParams.update({
        'font.family':      'sans-serif',
        'font.size':        9,
        'axes.linewidth':   0.6,
        'axes.spines.top':  False,
        'axes.spines.right':False,
        'xtick.major.width': 0.6,
        'ytick.major.width': 0.6,
        'xtick.major.size':  3,
        'ytick.major.size':  3,
        'legend.frameon':   False,
        'legend.fontsize':  8,
        'pdf.fonttype':     42,   # TrueType in PDF/EPS — embeds properly
        'ps.fonttype':      42,
    })

    for grp_key, grp_label in CATEGORY_LABELS.items():
        grp_curves = [d for d in curves if d['group'] == grp_key]
        if not grp_curves:
            continue

        modes = modes_3area if _GROUP_AREAS.get(grp_key, 1) == 3 else modes_1area
        by_mode = {m: [d['steps'] for d in grp_curves if d['mode'] == m] for m in modes}
        all_steps = [s for ss in by_mode.values() for s in ss]
        if not all_steps:
            continue
        x_max = max(s[-1][0] for s in all_steps)

        slug = grp_key.removeprefix('run_').replace('_', '-')

        for fmt in ('png', 'eps'):
            fig, ax = plt.subplots(figsize=(5.5, 2.8))

            for mode in modes:
                mode_curves = by_mode[mode]
                if not mode_curves:
                    continue
                color = _COLORS[mode]
                xs, mat = _sample_curves(mode_curves, x_max)
                mean = mat.mean(axis=0)
                std  = mat.std(axis=0)

                if fmt == 'png':
                    # PNG: faint individual traces (alpha-based)
                    for steps in mode_curves:
                        arr = np.array(steps)
                        ax.step(arr[:, 0], arr[:, 1], where='post',
                                color=color, linewidth=0.5, alpha=0.18)
                else:
                    # EPS: alpha unsupported — use hatch band for spread
                    ax.fill_between(xs, np.clip(mean - std, 0, 1), np.clip(mean + std, 0, 1),
                                    edgecolor=color, facecolor='none',
                                    linewidth=0.3, hatch='////')

                ax.plot(xs, mean, color=color, linewidth=2.0, label=_MODE_LABELS.get(mode, mode.capitalize()))

            ax.set_xlim(0, x_max)
            ax.set_ylim(-0.02, 1.05)
            ax.yaxis.set_major_formatter(mticker.PercentFormatter(xmax=1.0, decimals=0))
            ax.yaxis.set_major_locator(mticker.MultipleLocator(0.25))
            ax.set_xlabel('Time (s)', labelpad=4)
            ax.set_ylabel('Inspection progress', labelpad=6)
            ax.grid(axis='y', linewidth=0.4, color='#e1e0d9')
            ax.legend(loc='lower right')
            fig.tight_layout(pad=0.6)

            out = figures_dir / f'utilization_{slug}.{fmt}'
            dpi = 300 if fmt == 'png' else None
            fig.savefig(out, format=fmt, dpi=dpi, bbox_inches='tight')
            print(f'  saved {out}')
            plt.close(fig)


# ---------------------------------------------------------------------------
# Failure-timing figure variants
# ---------------------------------------------------------------------------

def generate_failure_timing_figures(curves: list[dict], figures_dir: Path,
                                    active_modes: list[str] | None = None,
                                    active_modes_3area: list[str] | None = None) -> None:
    """
    Like generate_figures but adds a dot on each individual run's curve at the
    moment each failure was injected. Skips the no-failure group. Outputs files
    named utilization_<slug>_failure_timing.{png,eps}.
    """
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import matplotlib.ticker as mticker

    modes_1area = active_modes       if active_modes       is not None else list(_MODES)
    modes_3area = active_modes_3area if active_modes_3area is not None else modes_1area

    figures_dir.mkdir(parents=True, exist_ok=True)

    plt.rcParams.update({
        'font.family':      'sans-serif',
        'font.size':        9,
        'axes.linewidth':   0.6,
        'axes.spines.top':  False,
        'axes.spines.right':False,
        'xtick.major.width': 0.6,
        'ytick.major.width': 0.6,
        'xtick.major.size':  3,
        'ytick.major.size':  3,
        'legend.frameon':   False,
        'legend.fontsize':  8,
        'pdf.fonttype':     42,
        'ps.fonttype':      42,
    })

    for grp_key, grp_label in CATEGORY_LABELS.items():
        if grp_key not in _FAILURE_GROUPS:
            continue
        grp_curves = [d for d in curves if d['group'] == grp_key]
        if not grp_curves:
            continue

        modes = modes_3area if _GROUP_AREAS.get(grp_key, 1) == 3 else modes_1area
        by_mode = {m: [d for d in grp_curves if d['mode'] == m] for m in modes}
        all_steps = [d['steps'] for d in grp_curves]
        x_max = max(s[-1][0] for s in all_steps)
        slug = grp_key.removeprefix('run_').replace('_', '-')

        for fmt in ('png', 'eps'):
            fig, ax = plt.subplots(figsize=(5.5, 2.8))

            for mode in modes:
                mode_data = by_mode[mode]
                if not mode_data:
                    continue
                color = _COLORS[mode]
                mode_steps = [d['steps'] for d in mode_data]
                xs, mat = _sample_curves(mode_steps, x_max)
                mean = mat.mean(axis=0)
                std  = mat.std(axis=0)

                if fmt == 'png':
                    for d in mode_data:
                        arr = np.array(d['steps'])
                        ax.step(arr[:, 0], arr[:, 1], where='post',
                                color=color, linewidth=0.5, alpha=0.18)
                        for t_fail in d.get('failure_times', []):
                            u = _util_at_time(d['steps'], t_fail)
                            ax.plot(t_fail, u, 'o', color=_FAILURE_DOT_COLOR, markersize=4.5,
                                    markeredgecolor='black', markeredgewidth=0.7,
                                    alpha=0.85, zorder=5)
                else:
                    ax.fill_between(xs, np.clip(mean - std, 0, 1), np.clip(mean + std, 0, 1),
                                    edgecolor=color, facecolor='none',
                                    linewidth=0.3, hatch='////')
                    for d in mode_data:
                        for t_fail in d.get('failure_times', []):
                            u = _util_at_time(d['steps'], t_fail)
                            ax.plot(t_fail, u, 'o', color=_FAILURE_DOT_COLOR, markersize=4.5,
                                    markeredgecolor='black', markeredgewidth=0.7,
                                    zorder=5)

                ax.plot(xs, mean, color=color, linewidth=2.0, label=_MODE_LABELS.get(mode, mode.capitalize()))

            ax.set_xlim(0, x_max)
            ax.set_ylim(-0.02, 1.05)
            ax.yaxis.set_major_formatter(mticker.PercentFormatter(xmax=1.0, decimals=0))
            ax.yaxis.set_major_locator(mticker.MultipleLocator(0.25))
            ax.set_xlabel('Time (s)', labelpad=4)
            ax.set_ylabel('Inspection progress', labelpad=6)
            ax.grid(axis='y', linewidth=0.4, color='#e1e0d9')

            from matplotlib.lines import Line2D
            dot_handle = Line2D([0], [0], linestyle='none', marker='o',
                                markersize=4.5, color=_FAILURE_DOT_COLOR,
                                markeredgecolor='black', markeredgewidth=0.7,
                                label='Failure injection')
            handles, labels = ax.get_legend_handles_labels()
            ax.legend(handles + [dot_handle], labels + ['Failure injection'],
                      loc='lower right')
            fig.tight_layout(pad=0.6)

            out = figures_dir / f'utilization_{slug}_failure_timing.{fmt}'
            dpi = 300 if fmt == 'png' else None
            fig.savefig(out, format=fmt, dpi=dpi, bbox_inches='tight')
            print(f'  saved {out}')
            plt.close(fig)


# ---------------------------------------------------------------------------
# Relative-rate figures (baseline-normalised, Eq. 12)
# ---------------------------------------------------------------------------

def _exp_kernel_rate(steps: list[list], t_eval: 'np.ndarray', tau: float = 8.0) -> 'np.ndarray':
    """Causal exponential kernel rate estimate from a utilization step function.

    r(t) = Σ_{i: t_i ≤ t} Δu_i · exp(−(t − t_i) / τ)

    Each step represents one waypoint visit; Δu_i = steps[k+1][1] - steps[k][1].
    """
    rate = np.zeros(len(t_eval))
    arr = np.array(steps)
    if len(arr) < 2:
        return rate
    ts      = arr[1:, 0]
    deltas  = np.diff(arr[:, 1])
    for t_i, delta_u in zip(ts, deltas):
        if delta_u <= 0:
            continue
        idx = np.searchsorted(t_eval, t_i)
        if idx >= len(t_eval):
            continue
        rate[idx:] += delta_u * np.exp(-(t_eval[idx:] - t_i) / tau)
    return rate


def generate_relative_figures(curves: list[dict], figures_dir: Path,
                               active_modes: list[str] | None = None,
                               active_modes_3area: list[str] | None = None,
                               tau: float = 8.0) -> None:
    """Baseline-normalised inspection rate figures (utilization_<slug>_relative.{png,eps}).

    For each failure group, plots r_failure(t) − r_baseline(t) where r is the
    causal exponential kernel rate (Eq. 12, τ=8 s). Failure injection events are
    marked with dots labelled 'Disruption event'. No figure title is added.
    """
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import matplotlib.ticker as mticker
    from matplotlib.lines import Line2D

    modes_1area = active_modes       if active_modes       is not None else list(_MODES)
    modes_3area = active_modes_3area if active_modes_3area is not None else modes_1area

    figures_dir.mkdir(parents=True, exist_ok=True)

    plt.rcParams.update({
        'font.family':       'sans-serif',
        'font.size':         9,
        'axes.linewidth':    0.6,
        'axes.spines.top':   False,
        'axes.spines.right': False,
        'xtick.major.width': 0.6,
        'ytick.major.width': 0.6,
        'xtick.major.size':  3,
        'ytick.major.size':  3,
        'legend.frameon':    False,
        'legend.fontsize':   8,
        'pdf.fonttype':      42,
        'ps.fonttype':       42,
    })

    # Build baseline step lists indexed by (areas, count, mode)
    baseline_steps: dict[tuple, list] = {}
    for c in curves:
        if c['group'] not in _BASELINE_GROUPS:
            continue
        key = (c.get('areas', 1), c['count'], c['mode'])
        baseline_steps.setdefault(key, []).append(c['steps'])

    N_EVAL = 500

    for grp_key, grp_label in CATEGORY_LABELS.items():
        if grp_key not in _FAILURE_GROUPS:
            continue
        grp_curves = [d for d in curves if d['group'] == grp_key]
        if not grp_curves:
            continue

        areas_count = _GROUP_AREAS.get(grp_key, 1)
        modes = modes_3area if areas_count == 3 else modes_1area
        by_mode = {m: [d for d in grp_curves if d['mode'] == m] for m in modes}

        all_steps = [d['steps'] for d in grp_curves]
        x_max   = max(s[-1][0] for s in all_steps)
        t_eval  = np.linspace(0, x_max, N_EVAL)
        slug    = grp_key.removeprefix('run_').replace('_', '-')

        for fmt in ('png', 'eps'):
            fig, ax = plt.subplots(figsize=(5.5, 2.8))

            has_dots = False
            for mode in modes:
                mode_data = by_mode[mode]
                if not mode_data:
                    continue
                color = _COLORS[mode]

                # Compute (run, delta_rate) pairs — each run gets its own
                # per-(count, mode) baseline so counts aren't mixed.
                run_deltas: list[tuple[dict, np.ndarray]] = []
                for d in mode_data:
                    bkey = (areas_count, d['count'], mode)
                    b_list = baseline_steps.get(bkey, [])
                    if not b_list:
                        continue
                    b_mean = np.stack(
                        [_exp_kernel_rate(s, t_eval, tau) for s in b_list]
                    ).mean(axis=0)
                    run_rate = _exp_kernel_rate(d['steps'], t_eval, tau)
                    run_deltas.append((d, run_rate - b_mean))

                if not run_deltas:
                    continue

                delta_mat  = np.stack([dr for _, dr in run_deltas])
                mean_delta = delta_mat.mean(axis=0)
                std_delta  = delta_mat.std(axis=0)

                if fmt == 'png':
                    for d, delta in run_deltas:
                        ax.plot(t_eval, delta, color=color,
                                linewidth=0.5, alpha=0.18)
                        for t_fail in d.get('failure_times', []):
                            u_f = float(np.interp(t_fail, t_eval, delta))
                            ax.plot(t_fail, u_f, 'o', color=_FAILURE_DOT_COLOR,
                                    markersize=4.5, markeredgecolor='black',
                                    markeredgewidth=0.7, alpha=0.85, zorder=5)
                            has_dots = True
                else:
                    ax.fill_between(t_eval,
                                    mean_delta - std_delta,
                                    mean_delta + std_delta,
                                    edgecolor=color, facecolor='none',
                                    linewidth=0.3, hatch='////')
                    for d, delta in run_deltas:
                        for t_fail in d.get('failure_times', []):
                            u_f = float(np.interp(t_fail, t_eval, delta))
                            ax.plot(t_fail, u_f, 'o', color=_FAILURE_DOT_COLOR,
                                    markersize=4.5, markeredgecolor='black',
                                    markeredgewidth=0.7, zorder=5)
                            has_dots = True

                ax.plot(t_eval, mean_delta, color=color, linewidth=2.0,
                        label=_MODE_LABELS.get(mode, mode.capitalize()))

            ax.axhline(0, color='#888', linewidth=0.8, linestyle='--', alpha=0.6)
            ax.set_xlim(0, x_max)
            ax.set_xlabel('Time (s)', labelpad=4)
            ax.set_ylabel('Δ Inspection rate', labelpad=6)
            ax.grid(axis='y', linewidth=0.4, color='#e1e0d9')

            handles, labels_list = ax.get_legend_handles_labels()
            # Deduplicate (multiple counts produce duplicate mode labels)
            seen: dict[str, object] = {}
            for h, l in zip(handles, labels_list):
                if l not in seen:
                    seen[l] = h
            if has_dots:
                dot_handle = Line2D(
                    [0], [0], linestyle='none', marker='o',
                    markersize=4.5, color=_FAILURE_DOT_COLOR,
                    markeredgecolor='black', markeredgewidth=0.7,
                    label='Disruption event',
                )
                ax.legend(list(seen.values()) + [dot_handle],
                          list(seen.keys()) + ['Disruption event'],
                          loc='lower right')
            else:
                ax.legend(list(seen.values()), list(seen.keys()),
                          loc='lower right')

            fig.tight_layout(pad=0.6)
            out = figures_dir / f'utilization_{slug}_relative.{fmt}'
            dpi = 300 if fmt == 'png' else None
            fig.savefig(out, format=fmt, dpi=dpi, bbox_inches='tight')
            print(f'  saved {out}')
            plt.close(fig)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

_FRIENDLY_TO_MODE = {
    'hybrid':        'centralized',
    'powell':        'centralized_powell',
    'decentralized': 'decentralized',
    'cbba':          'decentralized_cbba',
}

def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output', type=Path, default=DEFAULT_OUTPUT)
    ap.add_argument('--results', type=Path, default=RESULTS_ROOT)
    ap.add_argument('--figures-dir', type=Path, default=None,
                    help='Directory to write per-category .eps and .png figures')
    ap.add_argument('--from-json', type=Path, default=None,
                    help='Skip bag reading; load cached curves from this JSON file')
    ap.add_argument('--modes', nargs='+',
                    choices=list(_FRIENDLY_TO_MODE),
                    default=list(_FRIENDLY_TO_MODE),
                    metavar='MODE',
                    help='Which modes to include for 1-area groups. Choices: hybrid, powell, '
                         'decentralized, cbba (default: all four). '
                         'Example: --modes powell decentralized cbba')
    ap.add_argument('--modes-3area', nargs='+',
                    choices=list(_FRIENDLY_TO_MODE),
                    default=None,
                    metavar='MODE',
                    help='Which modes to include for 3-area groups (default: same as --modes).')
    ap.add_argument('--ft-json', type=Path, default=None,
                    help='Load failure-times-enriched JSON (skips bag reads for _relative/'
                         '_failure_timing figures). Auto-saved alongside --from-json output.')
    args = ap.parse_args()
    active_modes       = [_FRIENDLY_TO_MODE[m] for m in args.modes]
    active_modes_3area = ([_FRIENDLY_TO_MODE[m] for m in args.modes_3area]
                          if args.modes_3area is not None else None)

    if args.from_json:
        print(f'[plot_utilization] loading cached curves from {args.from_json}')
        curves = load_json(args.from_json)
        print(f'[plot_utilization] {len(curves)} runs loaded from cache')
    else:
        print(f'[plot_utilization] scanning {args.results}')
        curves = collect_all_runs(args.results)
        print(f'[plot_utilization] {len(curves)} runs loaded')
        if not curves:
            print('[error] no curves computed — check bag paths and drone lists', file=sys.stderr)
            sys.exit(1)
        json_path = args.output.with_suffix('.json')
        save_json(curves, json_path)

    generate_html(curves, args.output, active_modes=active_modes)

    if args.figures_dir:
        print(f'[plot_utilization] exporting figures to {args.figures_dir}')
        generate_figures(curves, args.figures_dir,
                         active_modes=active_modes,
                         active_modes_3area=active_modes_3area)

        # Enrich with failure times (from bags or pre-saved ft-json)
        ft_json_path = args.ft_json
        if ft_json_path is None and args.from_json is not None:
            ft_json_path = args.from_json.with_stem(args.from_json.stem + '_ft')
        if ft_json_path is not None and ft_json_path.exists():
            print(f'[plot_utilization] loading failure times from {ft_json_path}')
            ft_data = load_json(ft_json_path)
            ft_map = {(d['group'], d['name']): d.get('failure_times', []) for d in ft_data}
            for c in curves:
                c['failure_times'] = ft_map.get((c['group'], c['name']), [])
        else:
            print(f'[plot_utilization] extracting failure times from bags …')
            enrich_with_failure_times(curves, args.results)
            # Cache enriched curves so future runs skip bag reads
            out_ft = (ft_json_path if ft_json_path is not None
                      else args.output.with_stem(args.output.stem + '_ft'))
            save_json(curves, out_ft)
            print(f'[plot_utilization] enriched curves cached → {out_ft}')

        generate_failure_timing_figures(curves, args.figures_dir,
                                        active_modes=active_modes,
                                        active_modes_3area=active_modes_3area)
        generate_relative_figures(curves, args.figures_dir,
                                  active_modes=active_modes,
                                  active_modes_3area=active_modes_3area)


if __name__ == '__main__':
    main()
