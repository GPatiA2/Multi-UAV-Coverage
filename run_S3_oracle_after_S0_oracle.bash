#!/bin/bash
# 40 S3 oracle runs (N=2-5 x 10, paired with campaign_S3_v2), queued after the S0 oracle runs.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_S3_oracle_after_S0_oracle.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
LOG=results/queue_hybrid_rerun.log
until grep -q "done S0_oracle" $LOG 2>/dev/null; do sleep 60; done
ip link set lo multicast on
echo "[$(date '+%F %T')] start S3_v2_oracle" >> $LOG
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S3_v2_oracle.yaml \
  --results-dir results/campaign_S3_v2 --timeout 900 --max-retries 1 --skip-done \
  --failed-experiments-file results/campaign_S3_v2/failed_oracle.yaml \
  > results/campaign_S3_v2_oracle.log 2>&1
echo "[$(date '+%F %T')] done S3_v2_oracle (rc=$?)" >> $LOG
