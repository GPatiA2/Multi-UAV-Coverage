#!/bin/bash
# Reruns the 5 oracle runs (S1, S4_v2) that hung on a lost path-lock grant, after
# the request-retransmit fix in pairwise_path_lock_plugin.cpp (rebuilt 2026-12-04).
# Old attempts -> results/_superseded_rerun_oracle_lock.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_rerun_oracle_lock.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
mkdir -p results/_superseded_rerun_oracle_lock
while read -r run; do
  for c in campaign_S1_FailRun campaign_S4_v2; do
    [ -d "results/$c/$run" ] && mv "results/$c/$run" results/_superseded_rerun_oracle_lock/
  done
done < results/rerun_oracle_lock.txt
echo "[$(date '+%F %T')] start rerun_oracle_lock"
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S1_FailRun.yaml \
  --results-dir results/campaign_S1_FailRun --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S1_FailRun/failed_rerun_oracle_lock.yaml > results/campaign_S1_rerun_oracle_lock.log 2>&1
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S4_v2_no_norecovery.yaml \
  --results-dir results/campaign_S4_v2 --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S4_v2/failed_rerun_oracle_lock.yaml > results/campaign_S4_v2_rerun_oracle_lock.log 2>&1
echo "[$(date '+%F %T')] done rerun_oracle_lock (rc=$?)"
