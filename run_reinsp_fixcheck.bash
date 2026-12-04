#!/bin/bash
# Re-inspection fix check (S3 N=4,5 one rep, every method); sequential.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_reinsp_fixcheck.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
name=reinsp_fixcheck
mkdir -p results/campaign_$name
echo "[$(date '+%F %T')] start $name"
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/$name.yaml \
  --results-dir results/campaign_$name --timeout 900 --max-retries 1 --skip-done \
  --failed-experiments-file results/campaign_$name/failed.yaml > results/campaign_$name.log 2>&1
echo "[$(date '+%F %T')] done $name (rc=$?)"
