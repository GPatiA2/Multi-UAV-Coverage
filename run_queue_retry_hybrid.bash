#!/bin/bash
# Retry pass limited to hybrid (centralized), after the mission_executor landing fix.
# Reruns only the hybrid runs without metrics.yaml; failed attempts go to _failed/.
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
for name in S1_FailRun S2_multi_drone_failure S4_multi_panel_drone_failure; do
  echo "[$(date '+%F %T')] retry-hybrid $name"
  for d in results/campaign_$name/*_centralized_r*/; do
    [[ -d $d ]] || continue
    if [[ ! -f $d/metrics.yaml ]]; then
      mkdir -p results/campaign_$name/_failed
      dst=results/campaign_$name/_failed/$(basename "$d")
      [[ -e $dst ]] && dst=${dst}_$(date +%s)
      mv "$d" "$dst"
    fi
  done
  python3 utils/subreaper.py python3 run_experiments.py --config experiments/paired/retry_hybrid/$name.yaml \
    --results-dir results/campaign_$name --timeout 900 --max-retries 1 --skip-done \
    --failed-experiments-file results/campaign_$name/failed_retry_hybrid.yaml >> results/campaign_$name.log 2>&1
  echo "[$(date '+%F %T')] done $name (rc=$?)"
done
