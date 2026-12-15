#!/bin/bash
# Automatic home tests: each case starts tron_sim.launch on its own ROS master (:11313),
# runs sim_scenario.py, and collects a JSON line per case into sim_results.jsonl.
# usage: bash run_sim_tests.sh [OUT_DIR]
HERE=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/noetic/setup.bash
export ROS_PACKAGE_PATH=$(dirname "$HERE"):$ROS_PACKAGE_PATH
export ROS_MASTER_URI=http://localhost:11313
export ROS_HOSTNAME=localhost
OUT=${1:-$HOME/tron_nav_sim/$(date +%Y%m%d_%H%M%S)}
mkdir -p "$OUT"
: > "$OUT/sim_results.jsonl"

run_case() {   # name, start x y yaw, goal x y, [box x y delay]
  local name=$1; shift
  roscore -p 11313 > "$OUT/$name.core.log" 2>&1 & local core=$!
  sleep 3
  roslaunch tron_nav tron_sim.launch start:="[$1, $2, $3]" > "$OUT/$name.launch.log" 2>&1 & local l=$!
  sleep 6
  local box=""
  [ -n "$6" ] && box="--box $6 $7 $8"
  [ "$6" = "ahead" ] && box="--box-ahead $7 $8"
  python3 "$HERE/tools/sim_scenario.py" --name "$name" --start $1 $2 $3 --goal $4 $5 $box --timeout 150 \
      | tail -1 | tee -a "$OUT/sim_results.jsonl"
  kill -INT $l; sleep 3; kill $core; sleep 2
}

run_case straight_4m     0.1 0.2 0   4.0 0.6
run_case box_on_path     0.1 0.2 0   4.0 0.6   2.0 0.5 4
run_case chair_pushed_in 0.1 0.2 0   4.0 0.6   ahead 0.95 3
run_case chair_close     0.1 0.2 0   4.0 0.6   ahead 0.75 3
run_case long_7m         0.1 0.2 0   7.5 0.8
run_case turn_back       4.0 0.6 0   0.5 0.3
run_case goal_in_keepout 0.1 0.2 0   -4.0 -2.0
echo "results: $OUT/sim_results.jsonl"
