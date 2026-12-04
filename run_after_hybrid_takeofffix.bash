#!/bin/bash
# After the hybrid retry pass: install the takeoff-aware mission_executor (a second
# failure while a re-planned drone is taking off cancelled the takeoff -> EMERGENCY)
# and retry the hybrid runs still without metrics.
cd "$(dirname "${BASH_SOURCE[0]}")"
while pgrep -f "[r]un_after_landfix.bash" > /dev/null; do sleep 60; done
[[ -f results/landfix_FAILED ]] && { echo "landfix failed earlier: nothing to do"; exit 0; }
cp mission_executor.py staged_fixes/mission_executor_landfix_only.py
cp staged_fixes/mission_executor_takeoff.py mission_executor.py
echo "[$(date '+%F %T')] takeoff fix installed: second hybrid retry pass"
./run_queue_retry_hybrid.bash
