#!/bin/bash
# Reruns the 25 S4_v2 runs listed in results/S4_v2_rerun25.txt (19 whose panel was
# re-auctioned to a failed drone + 6 failed runs) after the failed-drone fix.
# Old attempts are moved to results/_superseded_S4_v2_rerun25; no retries.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_S4_rerun25.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
mkdir -p results/_superseded_S4_v2_rerun25
while read -r run; do
  [ -d "results/campaign_S4_v2/$run" ] && mv "results/campaign_S4_v2/$run" results/_superseded_S4_v2_rerun25/
done < results/S4_v2_rerun25.txt
cp results/campaign_S4_v2/results.yaml results/_superseded_S4_v2_rerun25/results_before_rerun.yaml
echo "[$(date '+%F %T')] start S4_v2 rerun25"
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S4_v2_rerun25.yaml \
  --results-dir results/campaign_S4_v2 --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S4_v2/failed_rerun25.yaml > results/campaign_S4_v2_rerun25.log 2>&1
echo "[$(date '+%F %T')] done S4_v2 rerun25 (rc=$?)"
