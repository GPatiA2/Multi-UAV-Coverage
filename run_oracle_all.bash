#!/bin/bash
# Reruns every oracle run of S1 and S4_v2 (80) after the oracle clear fix
# (confirm only the assignments; late re-published clears were wiping new ones).
# Waits for run_rerun_hover.bash. Old oracle runs -> results/_superseded_oracle_all/<campaign>.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_oracle_all.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
until grep -q "done rerun_hover" results/queue_reinsp.log; do sleep 30; done
ip link set lo multicast on
for c in campaign_S1_FailRun campaign_S4_v2; do
  mkdir -p results/_superseded_oracle_all/$c
  mv results/$c/*_oracle_r* results/_superseded_oracle_all/$c/ 2>/dev/null
  cp results/$c/results.yaml results/_superseded_oracle_all/$c/results.yaml
done
echo "[$(date '+%F %T')] start oracle_all"
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S1_FailRun.yaml \
  --results-dir results/campaign_S1_FailRun --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S1_FailRun/failed_oracle_all.yaml > results/campaign_S1_oracle_all.log 2>&1
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S4_v2_no_norecovery.yaml \
  --results-dir results/campaign_S4_v2 --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S4_v2/failed_oracle_all.yaml > results/campaign_S4_v2_oracle_all.log 2>&1
echo "[$(date '+%F %T')] done oracle_all (rc=$?)"
