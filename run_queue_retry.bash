#!/bin/bash
# Second pass over the queue: reruns only the runs without metrics.yaml (failed or
# half-done in the first pass). Appends to the per-campaign logs.
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
for name in S3_rerun_N45 S1_FailRun S2_multi_drone_failure S4_multi_panel_drone_failure ablation_pathlock; do
  echo "[$(date '+%F %T')] retry $name"
  for d in results/campaign_$name/*/; do
    [[ $(basename "$d") == _* ]] && continue
    # keep the failed attempt (and its diagnostics/) out of the way of the rerun
    [[ -f $d/metrics.yaml ]] || { mkdir -p results/campaign_$name/_failed; mv "$d" results/campaign_$name/_failed/; }
  done
  python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/$name.yaml \
    --results-dir results/campaign_$name --timeout 900 --max-retries 1 --skip-done \
    --failed-experiments-file results/campaign_$name/failed_retry.yaml >> results/campaign_$name.log 2>&1
  echo "[$(date '+%F %T')] done $name (rc=$?)"
done
