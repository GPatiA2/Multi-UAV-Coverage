#!/bin/bash
# Wait for the cbba/oracle retries + landing-fix test, then retry the hybrid runs
# only if the test run produced metrics.
cd "$(dirname "${BASH_SOURCE[0]}")"
while pgrep -f "[r]un_nonhybrid_then_landfix.bash" > /dev/null; do sleep 60; done
if ls results/hybrid_landfix_test/*/metrics.yaml > /dev/null 2>&1; then
  echo "[$(date '+%F %T')] landfix test passed: starting hybrid retries"
  ./run_queue_retry_hybrid.bash
else
  echo "landfix test failed: hybrid retries NOT started" | tee results/landfix_FAILED
fi
