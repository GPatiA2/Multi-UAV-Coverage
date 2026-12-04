#!/bin/bash
# Reruns S4_v2 oracle N=5 r7: its panel anomaly arrived while the oracle was rewriting the KBs (no owner, no re-auction).
#
# Old attempts are moved to results/_superseded_S4_v2_rerun_oracle_r7; no retries.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_S4_rerun_oracle_r7.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
mkdir -p results/_superseded_S4_v2_rerun_oracle_r7
while read -r run; do
  [ -d "results/campaign_S4_v2/$run" ] && mv "results/campaign_S4_v2/$run" results/_superseded_S4_v2_rerun_oracle_r7/
done < results/S4_v2_rerun_oracle_r7.txt
cp results/campaign_S4_v2/results.yaml results/_superseded_S4_v2_rerun_oracle_r7/results_before_rerun.yaml
echo "[$(date '+%F %T')] start S4_v2 rerun_oracle_r7"
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S4_v2_rerun25.yaml \
  --results-dir results/campaign_S4_v2 --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S4_v2/failed_rerun_oracle_r7.yaml > results/campaign_S4_v2_rerun_oracle_r7.log 2>&1
echo "[$(date '+%F %T')] done S4_v2 rerun_oracle_r7 (rc=$?)"
