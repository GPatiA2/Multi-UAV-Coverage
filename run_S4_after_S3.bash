#!/bin/bash
# Replaces the S4 step of run_queue_reinsp.bash: waits for the S3_v2 campaign to
# finish, then runs S4_v2 WITHOUT automatic retries (policy 2026-12-02: a run that
# fails is excluded from the paper, never relaunched).
#   docker exec emlanding bash -ic 'cd ~/projects/project_coresense && ./run_S4_after_S3.bash <S3 pid>'
cd "$(dirname "${BASH_SOURCE[0]}")"
while kill -0 "$1" 2>/dev/null; do sleep 30; done
echo "[$(date '+%F %T')] S3_v2 finished"
ip link set lo multicast on
name=S4_v2
echo "[$(date '+%F %T')] start $name"
mkdir -p results/campaign_$name
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S4_v2_no_norecovery.yaml \
  --results-dir results/campaign_$name --timeout 900 --max-retries 0 --skip-done \
  --failed-experiments-file results/campaign_$name/failed.yaml > results/campaign_$name.log 2>&1
echo "[$(date '+%F %T')] done $name (rc=$?)"
