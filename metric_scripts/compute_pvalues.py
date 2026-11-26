"""
Welch's t-test pairwise comparisons for sigma and rho across all
failure scenarios, fleet sizes, and coordination modes.

Output: results/pvalue_table.csv
"""

import yaml
import csv
from pathlib import Path
from itertools import combinations
from scipy import stats
from statsmodels.stats.multitest import multipletests

PROJECT_DIR = Path(__file__).parent.parent
METRICS_FILE = PROJECT_DIR / "results" / "degradation_metrics6.yaml"
OUT_CSV = PROJECT_DIR / "results" / "pvalue_table.csv"

# Maps YAML keys → paper labels
SCENARIO_MAP = {
    "run_1_drone_failure":    "S1",
    "run_multi_drone_failure": "S2",
    "run_multi_panel_failure": "S3",
    "run_drone_panel_failure": "S4",
}

MODE_MAP = {
    "centralized_powell": "Hybrid",
    "decentralized":      "Auction",
    "decentralized_cbba": "CBBA",
}

COUNT_MAP = {
    "count2": 2,
    "count3": 3,
    "count4": 4,
    "count5": 5,
}

METRICS = ["sigma", "rho"]


def extract_runs(entry: dict, metric: str) -> list[float]:
    """Return per-run metric values from a mode/count entry."""
    return [r[metric] for r in entry.get("runs", []) if metric in r]


def main():
    with open(METRICS_FILE) as f:
        data = yaml.safe_load(f)

    failure_groups = data["failure_groups"]

    rows = []

    for yaml_scenario, scenario_label in SCENARIO_MAP.items():
        if yaml_scenario not in failure_groups:
            continue
        group = failure_groups[yaml_scenario]["modes"]

        # Only compare the three paper modes
        paper_modes = {k: v for k, v in MODE_MAP.items() if k in group}

        for count_key, n_drones in COUNT_MAP.items():
            mode_data = {}
            for yaml_mode, label in paper_modes.items():
                entry = group[yaml_mode].get(count_key)
                if entry is None:
                    continue
                for metric in METRICS:
                    vals = extract_runs(entry, metric)
                    if vals:
                        mode_data[(label, metric)] = vals

            # Pairwise t-tests
            for metric in METRICS:
                pairs = list(combinations(list(MODE_MAP.values()), 2))
                for mA, mB in pairs:
                    valsA = mode_data.get((mA, metric))
                    valsB = mode_data.get((mB, metric))
                    if valsA is None or valsB is None:
                        continue
                    if len(valsA) < 2 or len(valsB) < 2:
                        continue

                    t_stat, p_raw = stats.ttest_ind(valsA, valsB, equal_var=False)

                    meanA = sum(valsA) / len(valsA)
                    meanB = sum(valsB) / len(valsB)

                    rows.append({
                        "scenario":   scenario_label,
                        "N":          n_drones,
                        "metric":     metric,
                        "mode_A":     mA,
                        "mode_B":     mB,
                        "n_A":        len(valsA),
                        "n_B":        len(valsB),
                        "mean_A":     round(meanA, 4),
                        "mean_B":     round(meanB, 4),
                        "t_stat":     round(t_stat, 4),
                        "p_raw":      round(p_raw, 6),
                        "p_fdr":      None,   # filled below
                        "significant_fdr": None,
                    })

    # Apply Benjamini-Hochberg FDR correction across all tests
    p_raws = [r["p_raw"] for r in rows]
    if p_raws:
        reject, p_fdr, _, _ = multipletests(p_raws, alpha=0.05, method="fdr_bh")
        for row, pf, sig in zip(rows, p_fdr, reject):
            row["p_fdr"]           = round(float(pf), 6)
            row["significant_fdr"] = bool(sig)

    # Write CSV
    fieldnames = [
        "scenario", "N", "metric", "mode_A", "mode_B",
        "n_A", "n_B", "mean_A", "mean_B",
        "t_stat", "p_raw", "p_fdr", "significant_fdr",
    ]
    with open(OUT_CSV, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    print(f"Written {len(rows)} rows to {OUT_CSV}")

    # Print summary
    print(f"\n{'Scenario':4} {'N':2} {'Metric':6} {'A':8} vs {'B':8}  "
          f"{'mean_A':>7} {'mean_B':>7}  {'p_raw':>8}  {'p_fdr':>8}  sig")
    print("-" * 80)
    for r in rows:
        sig_mark = "*" if r["significant_fdr"] else " "
        print(f"{r['scenario']:4} {r['N']:2} {r['metric']:6} "
              f"{r['mode_A']:8} vs {r['mode_B']:8}  "
              f"{r['mean_A']:7.4f} {r['mean_B']:7.4f}  "
              f"{r['p_raw']:8.4f}  {r['p_fdr']:8.4f}  {sig_mark}")


if __name__ == "__main__":
    main()
