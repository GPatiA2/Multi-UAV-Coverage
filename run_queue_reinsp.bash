#!/bin/bash
# Relaunch S3 and S4 after the re-inspection fixes (KB removal race, run end with
# pending re-inspections, hybrid re-inspecting the scheduled panel), sequentially.
# Old campaigns stay in results/campaign_S3*, campaign_S4_*; new ones get _v2.
#   docker exec emlanding bash -ic 'cd ~/projects/project_coresense && ./run_queue_reinsp.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
for pair in S3_multi_panel_failure_runs:S3_v2 S4_multi_panel_drone_failure:S4_v2; do
  cfg=${pair%%:*}; name=${pair##*:}
  echo "[$(date '+%F %T')] start $name"
  mkdir -p results/campaign_$name
  python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/$cfg.yaml \
    --results-dir results/campaign_$name --timeout 900 --max-retries 1 --skip-done \
    --failed-experiments-file results/campaign_$name/failed.yaml > results/campaign_$name.log 2>&1
  echo "[$(date '+%F %T')] done $name (rc=$?)"
done
