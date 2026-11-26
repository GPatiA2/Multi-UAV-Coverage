#!/usr/bin/env python3
"""
Compute post-failure degradation metrics from utilization curves.

Two metrics (both literature-backed):

  σ  — Performance Area Ratio (Zhou et al., RESS 2024)
       σ = AUC(run) / AUC(baseline)
       where AUC is the trapezoidal integral of the utilization step-function.
       σ ∈ (0, 1]; 1 = no degradation, < 1 = capacity throughput lost.

  ρ  — Time-Based Resilience (Feng et al., JMS 2022)
       ρ = exp(−(makespan_run − makespan_nominal) / makespan_nominal)
       ρ ∈ (0, 1]; 1 = no delay, < 1 = mission took longer due to failure.

Baseline (nominal) values are derived from the no-failure group matched by
(areas, count, mode). Both metrics are dimensionless and comparable across
drone counts and mission sizes.

When the input JSON contains curves from multiple area configurations (areas=1
and areas=3), the analysis is run independently for each and a comparison
section is added to the output.

Usage:
    python3 metric_scripts/compute_degradation_metrics.py [--json PATH] [--out PATH]
    python3 metric_scripts/compute_degradation_metrics.py --json utilization_curves_all.json
"""

import argparse
import json
import math
import statistics
from pathlib import Path
from typing import Optional

import yaml

SCRIPT_DIR = Path(__file__).parent
PROJECT_DIR = SCRIPT_DIR.parent
DEFAULT_JSON = PROJECT_DIR / "utilization_curves.json"
DEFAULT_OUT  = PROJECT_DIR / "results" / "degradation_metrics.yaml"

BASELINE_GROUPS = {"run_0_failures", "3_areas_no_failure"}

CATEGORY_LABELS = {
    "run_0_failures":           "No Failure",
    "run_1_drone_failure":      "1 Drone Failure",
    "run_drone_panel_failure":  "Drone + Panel Failure",
    "run_multi_drone_failure":  "Multi-Drone Failure",
    "run_multi_panel_failure":  "Multi-Panel Failure",
}


# ---------------------------------------------------------------------------
# Core math
# ---------------------------------------------------------------------------

def auc_at(steps: list[list], t_max: float) -> float:
    """Exact area under the utilization step-function up to t_max.

    The step-function is right-continuous and piecewise-constant: the value
    on interval [t_i, t_{i+1}) is u_i.  Each segment contributes a rectangle
    of height u_i and width (t_{i+1} − t_i), clamped to t_max.

    Key detail: timestamp rounding in utilization_over_time() can produce
    duplicate t values (two waypoints visited within 10 ms of each other).
    These produce zero-width rectangles that must be *skipped* (continue),
    not used to break the loop early.  Exiting is only correct when we have
    advanced past t_max.
    """
    total = 0.0
    for i in range(1, len(steps)):
        t0, u0 = steps[i - 1]
        t1, _  = steps[i]
        if t0 >= t_max:          # fully past the horizon — stop
            break
        width = min(t1, t_max) - t0
        if width <= 0:           # duplicate timestamp — skip, do NOT break
            continue
        total += u0 * width
        if t1 >= t_max:          # reached the horizon — stop
            break
    return total


def sigma(run_steps: list[list], baseline_auc_at_horizon: float,
          t_horizon: float) -> Optional[float]:
    """Performance Area Ratio (σ) evaluated over a common time horizon.

    σ = AUC(run, t_horizon) / mean_AUC(baseline_runs, t_horizon)

    t_horizon is the mean no-failure makespan for the matching (count, mode).
    Using the MEAN baseline AUC (averaged over all no-failure reps) as the
    denominator makes the metric stable and not sensitive to any single run.

    σ is capped at 1.0: values > 1 arise only when the failure run finishes
    faster than the baseline (ρ > 1), meaning no degradation occurred — we
    report this as full performance retention.

    Returns None if baseline AUC is zero.
    """
    if baseline_auc_at_horizon <= 0:
        return None
    run_a = auc_at(run_steps, t_horizon)
    return min(1.0, run_a / baseline_auc_at_horizon)


def rho(makespan_run: float, makespan_nominal: float) -> Optional[float]:
    """Time-Based Resilience (ρ). Returns None if nominal is zero."""
    if makespan_nominal <= 0:
        return None
    delay_ratio = (makespan_run - makespan_nominal) / makespan_nominal
    return math.exp(-delay_ratio)


# ---------------------------------------------------------------------------
# Aggregation helpers
# ---------------------------------------------------------------------------

def _stats(values: list[float]) -> dict:
    if not values:
        return {"n": 0, "mean": None, "std": None, "min": None, "max": None}
    n = len(values)
    mean = statistics.mean(values)
    std  = statistics.pstdev(values)   # population std (consistent with sample size)
    return {
        "n":    n,
        "mean": round(mean, 4),
        "std":  round(std, 4),
        "min":  round(min(values), 4),
        "max":  round(max(values), 4),
    }


# ---------------------------------------------------------------------------
# Main computation
# ---------------------------------------------------------------------------

def compute(curves: list[dict]) -> dict:
    # 1. Build baselines: (areas, count, mode) → {auc, makespan}
    #    Key includes 'areas' so 1-area and 3-area baselines are separate.
    baselines: dict[tuple, dict] = {}
    for c in curves:
        if c["group"] not in BASELINE_GROUPS:
            continue
        key = (c.get("areas", 1), c["count"], c["mode"])
        run_makespan = c["steps"][-1][0]
        run_auc      = auc_at(c["steps"], run_makespan)
        if key not in baselines:
            baselines[key] = {"aucs": [], "makespans": [], "repr_steps": []}
        baselines[key]["aucs"].append(run_auc)
        baselines[key]["makespans"].append(run_makespan)
        baselines[key]["repr_steps"].append(c["steps"])

    # Collapse to mean.
    # For σ we need the mean AUC evaluated at T_nominal (the mean makespan),
    # so we re-evaluate each baseline run at T_nominal after computing it.
    baseline_means: dict[tuple, dict] = {}
    for key, v in baselines.items():
        mean_mksp = statistics.mean(v["makespans"])
        # Re-evaluate each baseline's AUC at the common horizon T_nominal
        aucs_at_horizon = [auc_at(steps, mean_mksp) for steps in v["repr_steps"]]
        baseline_means[key] = {
            "auc":              statistics.mean(v["aucs"]),       # original AUC
            "auc_at_horizon":   statistics.mean(aucs_at_horizon), # AUC at T_nominal
            "makespan":         mean_mksp,
            "n":                len(v["aucs"]),
        }

    # 2. Compute per-run metrics for failure groups
    #    Structure: group → mode → count → list of per-run dicts
    per_run: dict = {}
    for c in curves:
        if c["group"] in BASELINE_GROUPS:
            continue
        grp   = c["group"]
        mode  = c["mode"]
        count = c["count"]
        areas = c.get("areas", 1)
        key   = (areas, count, mode)

        baseline = baseline_means.get(key)
        if baseline is None:
            continue

        t_horizon    = baseline["makespan"]        # common evaluation window = T_nominal
        run_auc      = auc_at(c["steps"], t_horizon)
        run_makespan = c["steps"][-1][0]
        run_util     = c["steps"][-1][1]    # final utilization fraction

        s = sigma(c["steps"], baseline["auc_at_horizon"], t_horizon)
        r = rho(run_makespan, baseline["makespan"])

        entry = {
            "run":        c["name"],
            "rep":        c.get("rep", 0),
            "areas":      areas,
            "n_wps":      c["n_wps"],
            "final_util": round(run_util, 4),
            "makespan":   round(run_makespan, 2),
            "auc":        round(run_auc, 4),
            "sigma":      round(s, 4) if s is not None else None,
            "rho":        round(r, 4) if r is not None else None,
        }

        per_run.setdefault(grp, {}).setdefault(mode, {}).setdefault(count, []).append(entry)

    # 3. Aggregate: group → mode → count → stats
    results = {
        "baselines": {
            f"{k[0]}areas_count{k[1]}_{k[2]}": {
                "areas":           k[0],
                "count":           k[1],
                "mode":            k[2],
                "n":               v["n"],
                "mean_makespan_s": round(v["makespan"], 2),
                "mean_auc":        round(v["auc"], 4),
            }
            for k, v in baseline_means.items()
        },
        "failure_groups": {},
    }

    for grp, by_mode in per_run.items():
        grp_label = CATEGORY_LABELS.get(grp, grp)
        grp_out: dict = {"label": grp_label, "modes": {}}

        for mode, by_count in by_mode.items():
            mode_out: dict = {}

            for count, runs in sorted(by_count.items()):
                sigmas   = [r["sigma"]      for r in runs if r["sigma"]      is not None]
                rhos     = [r["rho"]        for r in runs if r["rho"]        is not None]
                utils    = [r["final_util"] for r in runs]
                makespans= [r["makespan"]   for r in runs]

                mode_out[f"count{count}"] = {
                    "n_runs":          len(runs),
                    "sigma":           _stats(sigmas),
                    "rho":             _stats(rhos),
                    "final_util":      _stats(utils),
                    "makespan_s":      _stats(makespans),
                    "runs":            runs,
                }

            grp_out["modes"][mode] = mode_out

        results["failure_groups"][grp] = grp_out

    # 4. Per-fleet-size cross-scenario aggregate
    #    Pool ALL failure runs of the same (count, mode) regardless of group.
    #    Reveals the fleet-size moderation effect independently of failure type.
    per_count: dict[str, dict] = {}
    for grp, by_mode in per_run.items():
        for mode, by_count_inner in by_mode.items():
            for count, runs in by_count_inner.items():
                ck = f"count{count}"
                per_count.setdefault(ck, {}).setdefault(mode, []).extend(runs)

    fleet_size_summary: dict = {}
    for ck, by_mode in sorted(per_count.items()):
        fleet_size_summary[ck] = {}
        for mode, runs in sorted(by_mode.items()):
            sigmas    = [r["sigma"]      for r in runs if r["sigma"] is not None]
            rhos      = [r["rho"]        for r in runs if r["rho"]   is not None]
            utils     = [r["final_util"] for r in runs]
            makespans = [r["makespan"]   for r in runs]
            fleet_size_summary[ck][mode] = {
                "n_runs":     len(runs),
                "sigma":      _stats(sigmas),
                "rho":        _stats(rhos),
                "final_util": _stats(utils),
                "makespan_s": _stats(makespans),
            }

    results["fleet_size_summary"] = fleet_size_summary

    # 5. Area comparison: pool all failure runs by (areas, mode) across all
    #    counts and scenarios → shows pure area-count effect on σ and ρ.
    area_pool: dict = {}
    for grp, by_mode in per_run.items():
        for mode, by_count_inner in by_mode.items():
            for count, runs in by_count_inner.items():
                for run in runs:
                    ar = run["areas"]
                    area_pool.setdefault(ar, {}).setdefault(mode, []).append(run)

    area_comparison: dict = {}
    for ar in sorted(area_pool.keys()):
        area_comparison[f"{ar}_areas"] = {}
        for mode, runs in sorted(area_pool[ar].items()):
            sigmas    = [r["sigma"]      for r in runs if r["sigma"] is not None]
            rhos      = [r["rho"]        for r in runs if r["rho"]   is not None]
            utils     = [r["final_util"] for r in runs]
            area_comparison[f"{ar}_areas"][mode] = {
                "n_runs":     len(runs),
                "sigma":      _stats(sigmas),
                "rho":        _stats(rhos),
                "final_util": _stats(utils),
            }

    results["area_comparison"] = area_comparison

    return results


# ---------------------------------------------------------------------------
# Pretty console report
# ---------------------------------------------------------------------------

def print_report(results: dict) -> None:
    print("\n" + "=" * 72)
    print("  DEGRADATION METRICS REPORT")
    print("  σ = Performance Area Ratio  (Zhou et al., RESS 2024)")
    print("  ρ = Time-Based Resilience   (Feng et al., JMS 2022)")
    print("=" * 72)

    print("\n── Baselines (no-failure) ──────────────────────────────────────────")
    for key, b in sorted(results["baselines"].items()):
        print(f"  {key:38s}  makespan={b['mean_makespan_s']:6.1f}s  "
              f"AUC={b['mean_auc']:.4f}  (n={b['n']})")

    for grp, grp_data in results["failure_groups"].items():
        print(f"\n── {grp_data['label']} {'─'*(55 - len(grp_data['label']))}")
        for mode, by_count in sorted(grp_data["modes"].items()):
            print(f"\n  [{mode}]")
            print(f"  {'Drones':>8}  {'n':>4}  {'σ mean':>8}  {'σ std':>7}  "
                  f"{'ρ mean':>8}  {'ρ std':>7}  {'final util':>10}  {'makespan':>9}")
            print("  " + "-" * 70)
            for cnt_key, data in sorted(by_count.items()):
                s = data["sigma"]
                r = data["rho"]
                u = data["final_util"]
                m = data["makespan_s"]

                def _fmt(d, key):
                    v = d.get(key)
                    return f"{v:.4f}" if v is not None else "  N/A "

                print(
                    f"  {cnt_key:>8}  {data['n_runs']:>4}  "
                    f"{_fmt(s,'mean'):>8}  {_fmt(s,'std'):>7}  "
                    f"{_fmt(r,'mean'):>8}  {_fmt(r,'std'):>7}  "
                    f"{_fmt(u,'mean'):>10}  {_fmt(m,'mean'):>9}"
                )

    # Per-fleet-size cross-scenario summary
    print("\n── Fleet-size cross-scenario summary (all failure types pooled) ────")
    print(f"\n  {'Count':>8}  {'Mode':>18}  {'n':>4}  {'σ mean':>8}  {'σ std':>7}  "
          f"{'ρ mean':>8}  {'ρ std':>7}  {'final util':>10}")
    print("  " + "-" * 78)

    def _fmt(d, key):
        v = d.get(key)
        return f"{v:.4f}" if v is not None else "  N/A "

    for ck, by_mode in sorted(results["fleet_size_summary"].items()):
        for mode, data in sorted(by_mode.items()):
            s = data["sigma"]
            r = data["rho"]
            u = data["final_util"]
            print(
                f"  {ck:>8}  {mode:>18}  {data['n_runs']:>4}  "
                f"{_fmt(s,'mean'):>8}  {_fmt(s,'std'):>7}  "
                f"{_fmt(r,'mean'):>8}  {_fmt(r,'std'):>7}  "
                f"{_fmt(u,'mean'):>10}"
            )
        print()

    # Per-fleet-size breakdown by failure scenario
    print("\n── Fleet-size breakdown by failure scenario ────────────────────────")
    for ck in sorted(results["fleet_size_summary"].keys()):
        count_n = int(ck.replace("count", ""))
        print(f"\n  [{ck}]")
        print(f"  {'Scenario':32s}  {'Mode':18s}  {'n':>3}  "
              f"{'σ':>7}  {'ρ':>7}  {'util':>6}")
        print("  " + "-" * 80)
        for grp, grp_data in results["failure_groups"].items():
            label = grp_data["label"]
            for mode, by_count in sorted(grp_data["modes"].items()):
                cnt_key = f"count{count_n}"
                if cnt_key not in by_count:
                    continue
                data = by_count[cnt_key]
                s_mean = data["sigma"].get("mean")
                r_mean = data["rho"].get("mean")
                u_mean = data["final_util"].get("mean")
                s_str = f"{s_mean:.4f}" if s_mean is not None else "  N/A"
                r_str = f"{r_mean:.4f}" if r_mean is not None else "  N/A"
                u_str = f"{u_mean:.4f}" if u_mean is not None else "  N/A"
                print(f"  {label:32s}  {mode:18s}  {data['n_runs']:>3}  "
                      f"{s_str:>7}  {r_str:>7}  {u_str:>6}")

    # Area comparison (only printed when multiple area configs present)
    if len(results["area_comparison"]) > 1:
        print("\n── Area-count comparison (all scenarios & fleet sizes pooled) ──────")
        print(f"\n  {'Areas':>7}  {'Mode':>20}  {'n':>4}  {'σ mean':>8}  {'σ std':>7}  "
              f"{'ρ mean':>8}  {'ρ std':>7}  {'final util':>10}")
        print("  " + "-" * 80)
        for ar_key, by_mode in sorted(results["area_comparison"].items()):
            for mode, data in sorted(by_mode.items()):
                s = data["sigma"]
                r = data["rho"]
                u = data["final_util"]
                print(
                    f"  {ar_key:>7}  {mode:>20}  {data['n_runs']:>4}  "
                    f"{_fmt(s,'mean'):>8}  {_fmt(s,'std'):>7}  "
                    f"{_fmt(r,'mean'):>8}  {_fmt(r,'std'):>7}  "
                    f"{_fmt(u,'mean'):>10}"
                )
            print()

    print("\n" + "=" * 72 + "\n")


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--json", type=Path, default=DEFAULT_JSON,
                    help="Path to utilization_curves.json")
    ap.add_argument("--out",  type=Path, default=DEFAULT_OUT,
                    help="Path for YAML output")
    args = ap.parse_args()

    print(f"[compute_degradation_metrics] loading {args.json}")
    curves = json.loads(args.json.read_text())
    print(f"[compute_degradation_metrics] {len(curves)} curves loaded")

    results = compute(curves)

    print_report(results)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(yaml.dump(results, sort_keys=False, allow_unicode=True))
    print(f"[compute_degradation_metrics] report saved → {args.out}")


if __name__ == "__main__":
    main()
