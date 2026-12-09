#!/bin/bash
# Final step of the S0 queue (replaces the tail of run_S0_after_kappa.bash so S2 can be
# added while S0 runs): wait for the S0 campaign, then the paired analysis with S1, S2
# (as it is, pre-fix code, Guille 2026-12-09), S3_v2 and S4_v2, the S0 baseline and --refresh.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_analysis_after_S0.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
while pgrep -f "run_experiments.py --config experiments/paired/S0_nominal.yaml" > /dev/null; do sleep 30; done
echo "[$(date '+%F %T')] done S0_nominal" >> results/queue_S0.log
nice -n 10 python3 metric_scripts/paired_analysis.py results/campaign_S1_FailRun \
  results/campaign_S2_multi_drone_failure results/campaign_S3_v2 results/campaign_S4_v2 \
  --baseline results/campaign_S0_nominal --out results/paired_analysis_v2 --refresh \
  >> results/queue_S0.log 2>&1
echo "[$(date '+%F %T')] done analysis with S0 (rc=$?)" >> results/queue_S0.log
