#!/bin/bash
# cbba + oracle retry pass, then one hybrid N=4 test of the landing fix.
cd "$(dirname "${BASH_SOURCE[0]}")"
./run_queue_retry_nonhybrid.bash
echo "[$(date '+%F %T')] start hybrid_landfix_test"
python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/hybrid_landfix_test.yaml \
  --results-dir results/hybrid_landfix_test --timeout 900 --max-retries 0 \
  --failed-experiments-file results/hybrid_landfix_test/failed.yaml > results/hybrid_landfix_test.log 2>&1
n=$(ls results/hybrid_landfix_test/*/metrics.yaml 2>/dev/null | wc -l)
echo "[$(date '+%F %T')] hybrid_landfix_test: $n/1 runs with metrics"
