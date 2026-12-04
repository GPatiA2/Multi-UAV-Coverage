#!/bin/bash
# Install the staged oracle fix, run the fix check (2 hybrid + 2 oracle cells that used
# to hang) and start the retry pass only if all 4 runs produced metrics.
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
cp staged_fixes/kb_handlers_reauction_colaware.py config/kb_handlers_reauction_colaware.py
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/fixcheck_hybrid.yaml \
  --results-dir results/fixcheck_hybrid --timeout 900 --max-retries 0 \
  --failed-experiments-file results/fixcheck_hybrid/failed.yaml > results/fixcheck_hybrid.log 2>&1
n=$(ls results/fixcheck_hybrid/*/metrics.yaml 2>/dev/null | wc -l)
echo "[$(date '+%F %T')] fixcheck: $n/4 runs with metrics"
if [[ $n -eq 4 ]]; then
  ./run_queue_retry.bash
else
  echo "fixcheck failed: retry pass NOT started" | tee results/fixcheck_FAILED
fi
