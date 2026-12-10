#!/bin/bash
# Rerun every Hybrid run of the paper campaigns with the return-to-start term left out of
# Powell-BINPAT's cost (mission_executor.py --no-return-cost; Luna's altitude terms kept).
# Guille, 2026-12-10. The previous Hybrid runs were moved (not deleted) to
# results/_backup_hybrid_20261210/<campaign>/ before this runs.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_hybrid_rerun.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
LOG=results/queue_hybrid_rerun.log
for pair in S0_nominal:S0_nominal:1 S1_FailRun:S1_FailRun:1 S2_multi_drone_failure:S2_multi_drone_failure:1 \
            S3_multi_panel_failure_runs:S3_v2:1 S4_v2_no_norecovery:S4_v2:0; do
  IFS=: read cfg name retries <<< "$pair"
  echo "[$(date '+%F %T')] start $name" >> $LOG
  python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/hybrid_rerun/$cfg.yaml \
    --results-dir results/campaign_$name --timeout 900 --max-retries $retries --skip-done \
    --failed-experiments-file results/campaign_$name/failed_hybrid_rerun.yaml \
    > results/campaign_${name}_hybrid_rerun.log 2>&1
  echo "[$(date '+%F %T')] done $name (rc=$?)" >> $LOG
done
echo "[$(date '+%F %T')] done hybrid_rerun" >> $LOG
