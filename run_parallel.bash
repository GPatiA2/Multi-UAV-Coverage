#!/bin/bash
# Run one run_experiments.py campaign as N parallel workers inside the container.
# Each worker gets its own ROS_DOMAIN_ID, tmux server, KB-handler options file and
# launch log, so the stacks never see each other; runs are interleaved across workers
# (--shard k/N) and all land in the same results dir (one results_w<k>.yaml each).
#
#   ./run_parallel.bash <workers> <config.yaml> <results_dir> [extra run_experiments args]
#
# Blocks until every worker has finished (run it under nohup for a long campaign).
# Logs: <results_dir>/worker<k>.log. Stop: pkill -f 'run_experiments.py.*--shard'

set -e
workers=$1; config=$2; results=$3; shift 3
cd "$(dirname "${BASH_SOURCE[0]}")"
ip link set lo multicast on
mkdir -p "$results"
for ((k = 0; k < workers; k++)); do
  run=/tmp/ic_dcpp_w$k
  mkdir -p $run/tmux
  ROS_DOMAIN_ID=$((40 + k)) TMUX_TMPDIR=$run/tmux \
  KB_HANDLER_OPTS=$run/kb_handler_opts.json LAUNCH_LOG=$run/launch.log \
    nohup python3 utils/subreaper.py python3 run_experiments.py --config "$config" \
      --results-dir "$results" --shard $k/$workers "$@" > "$results/worker$k.log" 2>&1 &
  echo "worker $k: domain $((40 + k)), log $results/worker$k.log"
  sleep 20  # stagger stack launches
done
wait
echo "all $workers workers finished"
