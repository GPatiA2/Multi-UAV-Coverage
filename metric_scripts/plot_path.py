#!/usr/bin/env python3
"""
Compute mean-path-length-over-time curves from rosbags in results/.

For each bag: computes cumulative 3-D Euclidean distance flown by each drone,
then averages across drones to give "mean metres per drone" over mission time.

A flattening slope → drones are stationary (stall, CA lock, failure idle).

Outputs a self-contained HTML file with an interactive multi-panel chart, plus
optional per-category .eps/.png figures.

Usage:
    python3 plot_path.py [--output FILE] [--results DIR] [--figures-dir DIR]
    python3 plot_path.py --from-json path_curves.json --figures-dir figures/path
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

SCRIPT_DIR   = Path(__file__).parent
PROJECT_DIR  = SCRIPT_DIR.parent
RESULTS_ROOT = PROJECT_DIR / 'results' / 'used'
DEFAULT_OUTPUT = PROJECT_DIR / 'path_curves.html'

SKIP_SUFFIXES = ('_old_null',)

CATEGORY_LABELS = {
    'run_0_failures':           'No Failure',
    'run_1_drone_failure':      '1 Drone Failure',
    'run_drone_panel_failure':  'Drone + Panel Failure',
    'run_multi_drone_failure':  'Multi-Drone Failure',
    'run_multi_panel_failure':  'Multi-Panel Failure',
}

_SAMPLE_N = 300   # points sampled along the time axis for averaging


# ---------------------------------------------------------------------------
# Metadata parsing  (identical to plot_utilization.py)
# ---------------------------------------------------------------------------

def parse_meta(run_group: str, run_name: str) -> dict | None:
    if any(run_name.endswith(s) for s in SKIP_SUFFIXES):
        return None
    count_m = re.search(r'count(\d+)', run_name)
    mode_m  = re.search(r'_(centralized|decentralized)(?:_|$)', run_name)
    rep_m   = re.search(r'_r(\d+)(?:_|$)', run_name)
    if count_m is None or mode_m is None:
        return None
    return {
        'group': run_group,
        'name':  run_name,
        'count': int(count_m.group(1)),
        'mode':  mode_m.group(1),
        'rep':   int(rep_m.group(1)) if rep_m else 0,
    }


# ---------------------------------------------------------------------------
# Curve computation
# ---------------------------------------------------------------------------

def path_over_time(records: dict) -> tuple[list, int]:
    """
    Returns (points, n_drones).

    points: list of [t_seconds, avg_metres] at _SAMPLE_N evenly-spaced times.
    n_drones: number of drones that had pose data.

    t_seconds=0 is the earliest pose in the bag (same anchor as utilization).
    avg_metres is the mean cumulative 3-D Euclidean distance across all drones.
    """
    starts = [r.poses[0][0] for r in records.values() if r.poses]
    if not starts:
        return [], 0
    t0 = min(starts)

    drone_curves: list[tuple[np.ndarray, np.ndarray]] = []
    for ns, r in records.items():
        if len(r.poses) < 2:
            continue
        pts = np.array([(p[0] - t0, p[1], p[2], p[3]) for p in r.poses])
        diffs    = np.diff(pts[:, 1:], axis=0)
        segs     = np.linalg.norm(diffs, axis=1)
        cumdist  = np.concatenate([[0.0], np.cumsum(segs)])
        drone_curves.append((pts[:, 0], cumdist))

    n_drones = len(drone_curves)
    if n_drones == 0:
        return [], 0

    t_end = max(tc[-1] for tc, _ in drone_curves)
    xs = np.linspace(0.0, t_end, _SAMPLE_N)

    mat = np.zeros((n_drones, _SAMPLE_N))
    for i, (ts, cumdist) in enumerate(drone_curves):
        mat[i] = np.interp(xs, ts, cumdist)

    mean_dist = mat.mean(axis=0)
    points = [[round(float(x), 2), round(float(y), 2)]
              for x, y in zip(xs, mean_dist)]
    return points, n_drones


# ---------------------------------------------------------------------------
# Bag scanning
# ---------------------------------------------------------------------------

def process_run(run_group_dir: Path, run_dir: Path) -> dict | None:
    meta = parse_meta(run_group_dir.name, run_dir.name)
    if meta is None:
        return None

    bag_path = run_dir / 'bag'
    if not bag_path.is_dir():
        return None

    spec_files = list(run_dir.glob('tmp*.yaml'))
    if not spec_files:
        return None

    try:
        spec  = yaml.safe_load(spec_files[0].read_text())
        drones = spec.get('uavList', ['drone0'])
    except Exception:
        drones = ['drone0']

    try:
        from evaluate_metrics import read_bag
        records = read_bag(bag_path, drones)
        points, n_drones = path_over_time(records)
        if not points or n_drones == 0:
            print(f'  [skip] {run_dir.name}: no pose data', file=sys.stderr)
            return None
        meta['points']   = points
        meta['n_drones'] = n_drones
        return meta
    except Exception as e:
        print(f'  [skip] {run_dir.name}: {e}', file=sys.stderr)
        return None


def collect_all_runs(results_root: Path) -> list[dict]:
    curves = []
    for grp_dir in sorted(results_root.iterdir()):
        if not grp_dir.is_dir():
            continue
        if grp_dir.name not in CATEGORY_LABELS:
            continue
        runs = sorted(d for d in grp_dir.iterdir() if d.is_dir())
        n = len(runs)
        for i, run_dir in enumerate(runs):
            label = f'[{grp_dir.name}] {i+1}/{n} {run_dir.name}'
            print(f'  reading {label}', flush=True)
            result = process_run(grp_dir, run_dir)
            if result:
                curves.append(result)
    return curves


# ---------------------------------------------------------------------------
# JSON cache
# ---------------------------------------------------------------------------

def save_json(curves: list[dict], path: Path) -> None:
    path.write_text(json.dumps(curves, indent=2), encoding='utf-8')
    print(f'[done] curves cached → {path}')


def load_json(path: Path) -> list[dict]:
    return json.loads(path.read_text(encoding='utf-8'))


# ---------------------------------------------------------------------------
# HTML generation
# ---------------------------------------------------------------------------

HTML_TEMPLATE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Path Length Over Time</title>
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

  --s-cent:     #2a78d6;
  --s-decent:   #1baf7a;
  --s-cent-a:   rgba(42,120,214,0.18);
  --s-decent-a: rgba(27,175,122,0.18);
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
    --s-cent:     #3987e5;
    --s-decent:   #199e70;
    --s-cent-a:   rgba(57,135,229,0.14);
    --s-decent-a: rgba(25,158,112,0.14);
  }
}
:root[data-theme="dark"]  { color-scheme:dark;  --surface-1:#1a1a19;--surface-2:#0d0d0d;--text-primary:#fff;--text-secondary:#c3c2b7;--text-muted:#898781;--gridline:#2c2c2a;--baseline:#383835;--border:rgba(255,255,255,0.10);--s-cent:#3987e5;--s-decent:#199e70;--s-cent-a:rgba(57,135,229,0.14);--s-decent-a:rgba(25,158,112,0.14); }
:root[data-theme="light"] { color-scheme:light; --surface-1:#fcfcfb;--surface-2:#f9f9f7;--text-primary:#0b0b0b;--text-secondary:#52514e;--text-muted:#898781;--gridline:#e1e0d9;--baseline:#c3c2b7;--border:rgba(11,11,11,0.10);--s-cent:#2a78d6;--s-decent:#1baf7a;--s-cent-a:rgba(42,120,214,0.18);--s-decent-a:rgba(27,175,122,0.18); }

/* ── reset & base ───────────────────────────────────────────── */
*,*::before,*::after { box-sizing:border-box; margin:0; padding:0; }
body { background:var(--surface-2); color:var(--text-primary);
       font:14px/1.5 system-ui,-apple-system,"Segoe UI",sans-serif;
       padding:24px 20px 48px; }

/* ── layout ─────────────────────────────────────────────────── */
.page-header { max-width:960px; margin:0 auto 20px; display:flex; align-items:baseline; gap:12px; }
.page-title  { font-size:18px; font-weight:600; color:var(--text-primary); }
.theme-btn   { margin-left:auto; padding:4px 12px; border:1px solid var(--border);
               border-radius:4px; background:var(--surface-1); color:var(--text-secondary);
               cursor:pointer; font-size:12px; }

.controls   { max-width:960px; margin:0 auto 20px; display:flex; align-items:center; gap:8px; flex-wrap:wrap; }
.ctrl-label { font-size:12px; color:var(--text-muted); margin-right:2px; }
.chip       { padding:4px 12px; border-radius:20px; border:1px solid var(--border);
              background:var(--surface-1); color:var(--text-secondary);
              cursor:pointer; font-size:12px; user-select:none; }
.chip.active { background:var(--s-cent); color:#fff; border-color:transparent; }

.charts-col { max-width:960px; margin:0 auto; display:flex; flex-direction:column; gap:24px; }

.chart-card  { background:var(--surface-1); border-radius:8px;
               border:1px solid var(--border); padding:20px 24px 16px; position:relative; }
.chart-title { font-size:13px; font-weight:600; color:var(--text-primary); margin-bottom:16px; }

svg.chart { display:block; width:100%; overflow:visible; }

/* ── legend ─────────────────────────────────────────────────── */
.legend      { display:flex; gap:20px; margin-top:10px; }
.legend-item { display:flex; align-items:center; gap:6px; font-size:12px; color:var(--text-secondary); }
.legend-swatch { width:24px; height:3px; border-radius:2px; }

/* ── tooltip ────────────────────────────────────────────────── */
#tooltip { position:fixed; pointer-events:none; display:none;
           background:var(--surface-1); border:1px solid var(--border);
           border-radius:6px; padding:8px 12px; font-size:12px;
           color:var(--text-primary); box-shadow:0 4px 16px rgba(0,0,0,.12);
           z-index:100; line-height:1.6; }
#tooltip .tt-title { font-weight:600; margin-bottom:4px; }

/* ── table view ─────────────────────────────────────────────── */
.table-toggle { font-size:11px; color:var(--text-muted); cursor:pointer; margin-top:8px; display:inline-block; }
.data-table   { width:100%; border-collapse:collapse; font-size:11px; margin-top:8px; display:none; }
.data-table th, .data-table td { border:1px solid var(--gridline); padding:4px 8px; text-align:right; }
.data-table th { color:var(--text-muted); font-weight:500; background:var(--surface-2); }
.data-table td:first-child, .data-table th:first-child { text-align:left; }
</style>
</head>
<body>

<div class="page-header">
  <span class="page-title">Mean Path Length Per Drone Over Time</span>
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
const MODE_COLOR  = { centralized:'var(--s-cent)',   decentralized:'var(--s-decent)'   };
const MODE_COLOR_A= { centralized:'var(--s-cent-a)', decentralized:'var(--s-decent-a)' };
const MODES = ['centralized', 'decentralized'];

// ── state ───────────────────────────────────────────────────────────────────
let activeCount = 'all';

// ── chips ────────────────────────────────────────────────────────────────────
function buildChips() {
  const counts = [...new Set(DATA.map(d => d.count))].sort((a,b)=>a-b);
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
  r.setAttribute('data-theme', r.getAttribute('data-theme') === 'dark' ? 'light' : 'dark');
}

// ── chart geometry ────────────────────────────────────────────────────────────
const PAD = { top:10, right:16, bottom:36, left:56 };
const SVG_H = 200;

// ── sample mean curve ────────────────────────────────────────────────────────
function meanCurve(curves, xMax, yMax) {
  if (!curves.length) return [];
  const N = 300;
  const xs = Array.from({length:N}, (_,i) => i/(N-1)*xMax);
  const ys = xs.map(x => {
    const vals = curves.map(pts => {
      let v = 0;
      for (const [t,m] of pts) { if (t <= x) v = m; else break; }
      return v;
    });
    return vals.reduce((a,b)=>a+b,0)/vals.length;
  });
  return xs.map((x,i) => [x, ys[i]]);
}

// ── nice tick scale ───────────────────────────────────────────────────────────
function niceStep(range, nTicks) {
  const raw = range / nTicks;
  const mag = Math.pow(10, Math.floor(Math.log10(raw)));
  for (const f of [1, 2, 5, 10]) {
    if (f * mag >= raw) return f * mag;
  }
  return 10 * mag;
}

// ── SVG helper ────────────────────────────────────────────────────────────────
function svgEl(tag, attrs, parent) {
  const el = document.createElementNS('http://www.w3.org/2000/svg', tag);
  for (const [k,v] of Object.entries(attrs)) el.setAttribute(k, v);
  if (parent) parent.appendChild(el);
  return el;
}

function pointsToPath(pts, sx, sy) {
  if (!pts.length) return '';
  return pts.map(([t,m], i) => `${i===0?'M':'L'} ${sx(t)} ${sy(m)}`).join(' ');
}

// ── render card ───────────────────────────────────────────────────────────────
function renderCard(cat, filtered) {
  const card = document.createElement('div');
  card.className = 'chart-card';
  card.innerHTML = `<div class="chart-title">${cat.label}</div>`;

  const byMode = {};
  MODES.forEach(m => {
    byMode[m] = filtered.filter(d => d.group===cat.key && d.mode===m).map(d => d.points);
  });

  const allPts = Object.values(byMode).flat();
  if (!allPts.length) {
    card.innerHTML += `<p style="color:var(--text-muted);font-size:12px">No data for this selection.</p>`;
    return card;
  }

  const xMax = Math.max(...allPts.map(pts => pts[pts.length-1][0]));
  const yMax = Math.max(...allPts.map(pts => Math.max(...pts.map(p => p[1]))));
  const yTick = niceStep(yMax, 4);
  const yTop  = Math.ceil(yMax / yTick) * yTick;

  const svgW  = 880;
  const totalH = SVG_H + PAD.top + PAD.bottom;
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('class', 'chart');
  svg.setAttribute('viewBox', `0 0 ${svgW} ${totalH}`);
  svg.setAttribute('role', 'img');
  svg.setAttribute('aria-label', cat.label + ' mean path length over time');
  card.appendChild(svg);

  const g = svgEl('g', { transform:`translate(${PAD.left},${PAD.top})` }, svg);
  const W = svgW - PAD.left - PAD.right;
  const H = SVG_H;

  const sx = t => (t / xMax) * W;
  const sy = m => H - (m / yTop) * H;

  // Y gridlines
  const grpGrid = svgEl('g', {}, g);
  for (let v = 0; v <= yTop + 1e-6; v += yTick) {
    svgEl('line', { x1:0, x2:W, y1:sy(v), y2:sy(v),
      stroke:'var(--gridline)', 'stroke-width':'1' }, grpGrid);
    svgEl('text', {
      x:-6, y:sy(v), 'text-anchor':'end', 'dominant-baseline':'middle',
      fill:'var(--text-muted)', 'font-size':'10',
    }, grpGrid).textContent = v.toFixed(0) + 'm';
  }

  // X axis ticks
  const nTicks = Math.min(8, Math.floor(xMax/30));
  const tickStep = Math.ceil(xMax / Math.max(nTicks,1) / 10) * 10;
  for (let t = 0; t <= xMax; t += tickStep) {
    const x = sx(t);
    svgEl('line', { x1:x, x2:x, y1:H, y2:H+4, stroke:'var(--baseline)', 'stroke-width':'1' }, g);
    svgEl('text', { x, y:H+14, 'text-anchor':'middle',
      fill:'var(--text-muted)', 'font-size':'10' }, g).textContent = t + 's';
  }

  // Axes baseline
  svgEl('line', { x1:0, x2:W, y1:H, y2:H, stroke:'var(--baseline)', 'stroke-width':'1' }, g);
  svgEl('line', { x1:0, x2:0, y1:0, y2:H, stroke:'var(--baseline)', 'stroke-width':'1' }, g);

  // Axis labels
  svgEl('text', { x:W/2, y:H+30, 'text-anchor':'middle',
    fill:'var(--text-muted)', 'font-size':'11' }, g).textContent = 'Time (s)';
  const ylbl = svgEl('text', {
    x:-H/2, y:-44, 'text-anchor':'middle',
    fill:'var(--text-muted)', 'font-size':'11', transform:'rotate(-90)',
  }, g);
  ylbl.textContent = 'Mean distance per drone (m)';

  // Individual traces + means
  const meanData = {};
  MODES.forEach(mode => {
    const curves = byMode[mode];
    if (!curves.length) return;
    const color = MODE_COLOR[mode];

    curves.forEach(pts => {
      const d = pointsToPath(pts, sx, sy);
      svgEl('path', { d, fill:'none', stroke:color, 'stroke-width':'1', opacity:'0.28' }, g);
    });

    const mean = meanCurve(curves, xMax, yTop);
    const md = mean.map(([t,m],i)=>`${i===0?'M':'L'} ${sx(t)} ${sy(m)}`).join(' ');
    svgEl('path', { d:md, fill:'none', stroke:color, 'stroke-width':'2.5',
      'stroke-linejoin':'round' }, g);
    meanData[mode] = { mean, color };
  });

  // Crosshair + tooltip
  const crossV = svgEl('line', { x1:0, x2:0, y1:0, y2:H,
    stroke:'var(--text-muted)', 'stroke-width':'1',
    'stroke-dasharray':'4 3', opacity:0 }, g);

  const overlay = svgEl('rect', { x:0, y:0, width:W, height:H, fill:'transparent' }, g);
  overlay.style.cursor = 'crosshair';

  const tt = document.getElementById('tooltip');
  overlay.addEventListener('mousemove', e => {
    const rect = svg.getBoundingClientRect();
    const relX  = e.clientX - rect.left - PAD.left * rect.width / svgW;
    const dataX = relX / (rect.width * W / svgW) * xMax;
    if (dataX < 0 || dataX > xMax) { tt.style.display='none'; crossV.setAttribute('opacity',0); return; }

    crossV.setAttribute('x1', sx(dataX)); crossV.setAttribute('x2', sx(dataX));
    crossV.setAttribute('opacity', 0.6);

    let html = `<div class="tt-title">${cat.label} — t = ${dataX.toFixed(0)}s</div>`;
    MODES.forEach(mode => {
      const md = meanData[mode];
      if (!md) return;
      let v = 0;
      for (const [t,m] of md.mean) { if (t <= dataX) v = m; else break; }
      const dot = `<span style="display:inline-block;width:8px;height:8px;border-radius:50%;background:${md.color};margin-right:5px;vertical-align:middle"></span>`;
      html += `${dot}${mode}: <b>${v.toFixed(1)} m</b><br>`;
    });
    tt.innerHTML = html;
    tt.style.display = 'block';
    tt.style.left = (e.clientX + 14) + 'px';
    tt.style.top  = (e.clientY - 20) + 'px';
  });
  overlay.addEventListener('mouseleave', () => {
    tt.style.display = 'none';
    crossV.setAttribute('opacity', 0);
  });

  // Legend
  const leg = document.createElement('div');
  leg.className = 'legend';
  MODES.forEach(mode => {
    if (!byMode[mode].length) return;
    const item = document.createElement('div');
    item.className = 'legend-item';
    const hex = mode === 'centralized' ? '#2a78d6' : '#1baf7a';
    item.innerHTML = `<div class="legend-swatch" style="background:${hex}"></div> ${mode.charAt(0).toUpperCase()+mode.slice(1)}`;
    leg.appendChild(item);
  });
  card.appendChild(leg);

  // Accessible data table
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

// ── data table ────────────────────────────────────────────────────────────────
function buildTable(cat, filtered) {
  const rows = filtered.filter(d => d.group === cat.key);
  const tbl  = document.createElement('table');
  tbl.className = 'data-table';
  tbl.innerHTML = `<thead><tr>
    <th>Run</th><th>Mode</th><th>Count</th><th>Rep</th>
    <th>Drones</th><th>Final dist (m)</th><th>Makespan (s)</th>
  </tr></thead>`;
  const tbody = document.createElement('tbody');
  rows.forEach(d => {
    const last = d.points[d.points.length-1];
    const tr = document.createElement('tr');
    tr.innerHTML = `<td>${d.name}</td><td>${d.mode}</td><td>${d.count}</td><td>${d.rep}</td>
      <td>${d.n_drones}</td><td>${last[1].toFixed(1)}</td><td>${last[0].toFixed(1)}</td>`;
    tbody.appendChild(tr);
  });
  tbl.appendChild(tbody);
  return tbl;
}

// ── render ────────────────────────────────────────────────────────────────────
function render() {
  const filtered = activeCount === 'all' ? DATA : DATA.filter(d => d.count === activeCount);
  const container = document.getElementById('charts');
  container.innerHTML = '';
  CATS.forEach(cat => container.appendChild(renderCard(cat, filtered)));
}

buildChips();
render();
</script>
</body>
</html>
"""


def generate_html(curves: list[dict], output: Path) -> None:
    data_json = json.dumps(curves, separators=(',', ':'))
    html = HTML_TEMPLATE.replace('__DATA__', data_json)
    output.write_text(html, encoding='utf-8')
    print(f'[done] {len(curves)} curves → {output}')


# ---------------------------------------------------------------------------
# Matplotlib figure export
# ---------------------------------------------------------------------------

_COLORS = {
    'centralized':   '#2a78d6',
    'decentralized': '#1baf7a',
}
_MODES = ['centralized', 'decentralized']


def _sample_curves(curves: list[list], x_max: float, n: int = _SAMPLE_N) -> tuple:
    xs  = np.linspace(0, x_max, n)
    mat = np.zeros((len(curves), n))
    for i, pts in enumerate(curves):
        arr     = np.array(pts)
        mat[i]  = np.interp(xs, arr[:, 0], arr[:, 1])
    return xs, mat


def generate_figures(curves: list[dict], figures_dir: Path) -> None:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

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

    for grp_key, grp_label in CATEGORY_LABELS.items():
        grp_curves = [d for d in curves if d['group'] == grp_key]
        if not grp_curves:
            continue

        by_mode = {m: [d['points'] for d in grp_curves if d['mode'] == m] for m in _MODES}
        all_pts = [p for ps in by_mode.values() for p in ps]
        x_max   = max(p[-1][0] for p in all_pts)

        slug = grp_key.removeprefix('run_').replace('_', '-')

        for fmt in ('png', 'eps'):
            fig, ax = plt.subplots(figsize=(5.5, 2.8))

            for mode in _MODES:
                mode_curves = by_mode[mode]
                if not mode_curves:
                    continue
                color = _COLORS[mode]
                xs, mat = _sample_curves(mode_curves, x_max)
                mean = mat.mean(axis=0)
                std  = mat.std(axis=0)

                if fmt == 'png':
                    for pts in mode_curves:
                        arr = np.array(pts)
                        ax.plot(arr[:, 0], arr[:, 1],
                                color=color, linewidth=0.5, alpha=0.18)
                else:
                    ax.fill_between(xs, np.clip(mean - std, 0, None), mean + std,
                                    edgecolor=color, facecolor='none',
                                    linewidth=0.3, hatch='////')

                ax.plot(xs, mean, color=color, linewidth=2.0, label=mode.capitalize())

            ax.set_xlim(0, x_max)
            ax.set_ylim(0, None)
            ax.set_xlabel('Time (s)', labelpad=4)
            ax.set_ylabel('Mean distance per drone (m)', labelpad=6)
            ax.set_title(grp_label, fontsize=9, fontweight='bold', pad=6)
            ax.grid(axis='y', linewidth=0.4, color='#e1e0d9')
            ax.legend(loc='upper left')
            fig.tight_layout(pad=0.6)

            out = figures_dir / f'path_{slug}.{fmt}'
            dpi = 300 if fmt == 'png' else None
            fig.savefig(out, format=fmt, dpi=dpi, bbox_inches='tight')
            print(f'  saved {out}')
            plt.close(fig)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output',      type=Path, default=DEFAULT_OUTPUT)
    ap.add_argument('--results',     type=Path, default=RESULTS_ROOT)
    ap.add_argument('--figures-dir', type=Path, default=None,
                    help='Write per-category .eps and .png to this directory')
    ap.add_argument('--from-json',   type=Path, default=None,
                    help='Skip bag reading; load cached curves from this JSON file')
    args = ap.parse_args()

    if args.from_json:
        print(f'[plot_path] loading cached curves from {args.from_json}')
        curves = load_json(args.from_json)
        print(f'[plot_path] {len(curves)} runs loaded from cache')
    else:
        print(f'[plot_path] scanning {args.results}')
        curves = collect_all_runs(args.results)
        print(f'[plot_path] {len(curves)} runs loaded')
        if not curves:
            print('[error] no curves computed — check bag paths and drone lists', file=sys.stderr)
            sys.exit(1)
        json_path = args.output.with_suffix('.json')
        save_json(curves, json_path)

    generate_html(curves, args.output)

    if args.figures_dir:
        print(f'[plot_path] exporting figures to {args.figures_dir}')
        generate_figures(curves, args.figures_dir)


if __name__ == '__main__':
    main()
