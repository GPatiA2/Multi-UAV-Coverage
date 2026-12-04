#!/bin/bash
# Reruns S4_v2 CBBA N=4 r7 again after also stopping the running mission before each new route (overlapping auctions).
#
# Old attempts are moved to results/_superseded_S4_v2_rerun_r7b; no retries.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_S4_rerun_r7b.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
mkdir -p results/_superseded_S4_v2_rerun_r7b
while read -r run; do
  [ -d "results/campaign_S4_v2/$run" ] && mv "results/campaign_S4_v2/$run" results/_superseded_S4_v2_rerun_r7b/
done < results/S4_v2_rerun_r7.txt
cp results/campaign_S4_v2/results.yaml results/_superseded_S4_v2_rerun_r7b/results_before_rerun.yaml
echo "[$(date '+%F %T')] start S4_v2 rerun_r7b"
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S4_v2_rerun25.yaml \
  --results-dir results/campaign_S4_v2 --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_S4_v2/failed_rerun_r7b.yaml > results/campaign_S4_v2_rerun_r7b.log 2>&1
echo "[$(date '+%F %T')] done S4_v2 rerun_r7b (rc=$?)"
