#!/bin/bash
# Run the remaining paired campaigns one after another (sequential: 2 parallel
# workers saturated the 16-core host and broke runs, see results/parallel_check).
#   nohup ./run_queue.bash > results/queue.log 2>&1 &
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
for name in S3_rerun_N45 S1_FailRun S2_multi_drone_failure S4_multi_panel_drone_failure ablation_pathlock; do
  echo "[$(date '+%F %T')] start $name"
  mkdir -p results/campaign_$name
  python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/$name.yaml \
    --results-dir results/campaign_$name --timeout 900 --max-retries 1 --skip-done \
    --failed-experiments-file results/campaign_$name/failed.yaml > results/campaign_$name.log 2>&1
  echo "[$(date '+%F %T')] done $name (rc=$?)"
done
