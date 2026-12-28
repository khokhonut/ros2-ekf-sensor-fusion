#!/usr/bin/env bash
# Usage (after sourcing install/setup.bash): run_trial.sh [seed] [bag_dir]
seed=${1:-1}; bag=${2:-run_bag_$seed}
set -m  # job control, so the recorder receives SIGINT and closes the bag
ros2 launch ekf_fusion sim.launch.py seed:=$seed bag:=$bag > launch_$seed.log 2>&1 &
pid=$!
timeout 240 ros2 topic echo --once --qos-durability transient_local --qos-reliability reliable \
  /mission_done std_msgs/msg/Bool > /dev/null && sleep 1 || echo "timed out; see launch_$seed.log"
kill -INT -- -$pid; wait $pid
