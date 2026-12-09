#!/bin/bash
# Queue, one step at a time so nothing shares the CPU with the sims or the cache:
#   1. wait for the running paired_analysis --refresh (VISIT_THRESHOLD 0.5 m)
#   2. react_breakdown.py: per-failure T_react split and kappa (reads that cache)
#   3. S0 nominal reference (12 runs: hybrid, auction, CBBA x N=2-5, 1 run each)
#   4. paired analysis again with the S0 baseline, --refresh (metric fixes in the bag pass)
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_S0_after_kappa.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
while pgrep -f "paired_analysis.py.*--refresh" > /dev/null; do sleep 30; done
echo "[$(date '+%F %T')] start react_breakdown (kappa)" >> results/queue_S0.log
nice -n 10 python3 metric_scripts/react_breakdown.py results/campaign_S1_FailRun results/campaign_S4_v2 \
  --out results/paired_analysis > results/react_breakdown_kappa.log 2>&1
echo "[$(date '+%F %T')] done react_breakdown (rc=$?)" >> results/queue_S0.log
ip link set lo multicast on
echo "[$(date '+%F %T')] start S0_nominal" >> results/queue_S0.log
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S0_nominal.yaml \
  --results-dir results/campaign_S0_nominal --timeout 900 --max-retries 0 \
  --failed-experiments-file results/campaign_S0_nominal/failed.yaml > results/campaign_S0_nominal.log 2>&1
echo "[$(date '+%F %T')] done S0_nominal (rc=$?)" >> results/queue_S0.log
nice -n 10 python3 metric_scripts/paired_analysis.py results/campaign_S1_FailRun results/campaign_S3_v2 \
  results/campaign_S4_v2 --baseline results/campaign_S0_nominal --out results/paired_analysis_v2 --refresh \
  >> results/queue_S0.log 2>&1
echo "[$(date '+%F %T')] done analysis with S0 (rc=$?)" >> results/queue_S0.log
