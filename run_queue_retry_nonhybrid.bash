#!/bin/bash
# Retry pass limited to cbba + oracle (hybrid N>=4 parked until its hang is fixed).
# Reruns only the cbba/oracle runs without metrics.yaml; failed attempts go to _failed/.
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
for name in S1_FailRun S2_multi_drone_failure S4_multi_panel_drone_failure; do
  echo "[$(date '+%F %T')] retry-nonhybrid $name"
  for d in results/campaign_$name/*_cbba_r*/ results/campaign_$name/*_oracle_r*/; do
    [[ -d $d ]] || continue
    [[ -f $d/metrics.yaml ]] || { mkdir -p results/campaign_$name/_failed; mv "$d" results/campaign_$name/_failed/; }
  done
  python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/retry_nonhybrid/$name.yaml \
    --results-dir results/campaign_$name --timeout 900 --max-retries 1 --skip-done \
    --failed-experiments-file results/campaign_$name/failed_retry_nonhybrid.yaml >> results/campaign_$name.log 2>&1
  echo "[$(date '+%F %T')] done $name (rc=$?)"
done
