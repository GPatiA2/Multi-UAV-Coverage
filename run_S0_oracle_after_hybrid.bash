#!/bin/bash
# S0 oracle runs (4: N=2-5, oracle's own OR-Tools initial plan), queued after the
# hybrid rerun so the two never share the CPU.
#   docker exec -d emlanding bash -ic 'cd ~/projects/project_coresense && ./run_S0_oracle_after_hybrid.bash'
cd "$(dirname "${BASH_SOURCE[0]}")"
LOG=results/queue_hybrid_rerun.log
until grep -q "done hybrid_rerun" $LOG 2>/dev/null; do sleep 60; done
ip link set lo multicast on
echo "[$(date '+%F %T')] start S0_oracle" >> $LOG
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/S0_oracle.yaml \
  --results-dir results/campaign_S0_nominal --timeout 900 --max-retries 1 --skip-done \
  --failed-experiments-file results/campaign_S0_nominal/failed_oracle.yaml \
  > results/campaign_S0_oracle.log 2>&1
echo "[$(date '+%F %T')] done S0_oracle (rc=$?)" >> $LOG
