#!/bin/bash

source /root/platforms_ws/install/setup.bash

usage() {
    echo "  options:"
    echo "      -n: select drones namespace to launch, values are comma separated. By default, it will get all drones from config/config_cf.yaml"
    echo "      -k: kb_monitor config file. Default: config/kb_monitor_config_reauction_colaware.json"
    echo "      -g: launch using gnome-terminal instead of tmux. Default not set"
}

# Initialize variables with default values
drones_namespace_comma=""
kb_monitor_config="config/kb_monitor_config_reauction_rowaware.json"
use_gnome="false"

# Arg parser
while getopts "n:k:g" opt; do
  case ${opt} in
    n )
      drones_namespace_comma="${OPTARG}"
      ;;
    k )
      kb_monitor_config="${OPTARG}"
      ;;
    g )
      use_gnome="true"
      ;;
    \? )
      echo "Invalid option: -$OPTARG" >&2
      usage
      exit 1
      ;;
  esac
done

# If no drone namespaces are provided, get them from the crazyflie config file
if [ -z "$drones_namespace_comma" ]; then
  drones_namespace_comma=$(python3 utils/get_drones.py -p config/config_cf.yaml --sep ',')
fi
IFS=',' read -r -a drone_namespaces <<< "$drones_namespace_comma"

# Select between tmux and gnome-terminal
tmuxinator_mode="start"
tmuxinator_end="wait"
tmp_file="/tmp/as2_project_launch_${drone_namespaces[@]}.txt"
if [[ ${use_gnome} == "true" ]]; then
  tmuxinator_mode="debug"
  tmuxinator_end="> ${tmp_file} && python3 utils/tmuxinator_to_genome.py -p ${tmp_file} && wait"
fi

# Launch aerostack2 for each drone namespace
for namespace in ${drone_namespaces[@]}; do
  base_launch="false"
  if [[ ${namespace} == ${drone_namespaces[0]} ]]; then
    base_launch="true"
  fi
  eval "tmuxinator ${tmuxinator_mode} -n ${namespace} -p tmuxinator/aerostack2_cf_test.yaml \
    drone_namespace=${namespace} \
    base_launch=${base_launch} \
    kb_monitor_config=${kb_monitor_config} \
    ${tmuxinator_end}"

  sleep 0.1 # Wait for tmuxinator to finish
done

# Attach to tmux session (only when stdin is a real TTY — skip when called from a script)
if [[ ${use_gnome} == "false" ]] && [[ -t 0 ]]; then
  tmux attach-session -t ${drone_namespaces[0]}
# If tmp_file exists, remove it
elif [[ -f ${tmp_file} ]]; then
  rm ${tmp_file}
fi
