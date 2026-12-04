#!/bin/bash
# Reruns the 2 S4_v2 CBBA runs that hung (failed drone re-flew after its recovery auction), after the on_auction_completed fix.
#
# Old attempts are moved to results/_superseded_S4_v2_rerun2; no retries.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_S4_rerun2.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
mkdir -p results/_superseded_S4_v2_rerun2
while read -r run; do
  [ -d "results/campaign_S4_v2/$run" ] && mv "results/campaign_S4_v2/$run" results/_superseded_S4_v2_rerun2/
done < results/S4_v2_rerun2.txt
cp results/campaign_S4_v2/results.yaml results/_superseded_S4_v2_rerun2/results_before_rerun.yaml
echo "[$(date '+%F %T')] start S4_v2 rerun2"
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S4_v2_rerun25.yaml \
  --results-dir results/campaign_S4_v2 --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S4_v2/failed_rerun2.yaml > results/campaign_S4_v2_rerun2.log 2>&1
echo "[$(date '+%F %T')] done S4_v2 rerun2 (rc=$?)"
