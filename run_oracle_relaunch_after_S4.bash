#!/bin/bash
# Waits for S4_v2 to finish (its results.yaml appears), then reruns the oracle
# N=2-4 runs that hung (S4_v2_oracle_relaunch.yaml + --skip-done), no retries.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_oracle_relaunch_after_S4.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
while [ ! -f results/campaign_S4_v2/results.yaml ]; do sleep 30; done
sleep 30
# the relaunch rewrites results.yaml with only its own runs: keep the main one
cp results/campaign_S4_v2/results.yaml results/campaign_S4_v2/results_main.yaml
echo "[$(date '+%F %T')] S4_v2 finished; start oracle relaunch"
ip link set lo multicast on
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S4_v2_oracle_relaunch.yaml \
  --results-dir results/campaign_S4_v2 --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S4_v2/failed_oracle_relaunch.yaml > results/campaign_S4_v2_oracle_relaunch.log 2>&1
echo "[$(date '+%F %T')] done oracle relaunch (rc=$?)"
