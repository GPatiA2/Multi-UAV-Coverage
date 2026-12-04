#!/bin/bash
# Reruns the 10 S3_v2/S4_v2 runs (12 re-inspections) where a drone was already over
# the chosen panel, after the busy-panel rule (failure_injector + mission_executor).
# Waits for the oracle N5 r7 rerun first. Old attempts -> results/_superseded_rerun_hover.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_rerun_hover.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
until grep -q "done S4_v2 rerun_oracle_r7" results/queue_reinsp.log; do sleep 20; done
ip link set lo multicast on
mkdir -p results/_superseded_rerun_hover
while read -r run; do
  for c in campaign_S3_v2 campaign_S4_v2; do
    [ -d "results/$c/$run" ] && mv "results/$c/$run" results/_superseded_rerun_hover/
  done
done < results/rerun_hover.txt
for c in campaign_S3_v2 campaign_S4_v2; do cp results/$c/results.yaml results/_superseded_rerun_hover/${c}_results.yaml; done
echo "[$(date '+%F %T')] start rerun_hover"
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S3_v2_rerun_hover.yaml \
  --results-dir results/campaign_S3_v2 --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S3_v2/failed_rerun_hover.yaml > results/campaign_S3_v2_rerun_hover.log 2>&1
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S4_v2_no_norecovery.yaml \
  --results-dir results/campaign_S4_v2 --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S4_v2/failed_rerun_hover.yaml > results/campaign_S4_v2_rerun_hover.log 2>&1
echo "[$(date '+%F %T')] done rerun_hover (rc=$?)"
