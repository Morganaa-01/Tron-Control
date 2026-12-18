#!/bin/bash
# Automatic home tests: each case starts tron_sim.launch on its own ROS master (:11313),
# runs sim_scenario.py, and collects a JSON line per case into sim_results.jsonl.
# usage: [CASES="name1 name2"] [PLACE=lab] bash run_sim_tests.sh [OUT_DIR]
HERE=$(cd "$(dirname "$0")/.." && pwd)
source /opt/ros/noetic/setup.bash
# The package folder itself (its parent may hold another package.xml that hides it).
export ROS_PACKAGE_PATH=$HERE:$ROS_PACKAGE_PATH
chmod +x "$HERE"/scripts/*.py "$HERE"/tools/*.py 2>/dev/null   # git on Windows loses the x bit
export ROS_MASTER_URI=http://localhost:11313
export ROS_HOSTNAME=localhost
OUT=${1:-$HOME/tron_nav_sim/$(date +%Y%m%d_%H%M%S)}
mkdir -p "$OUT"
: > "$OUT/sim_results.jsonl"

run_case() {   # name, start x y yaw, goal x y, [extra sim_scenario.py args...]
  local name=$1 sx=$2 sy=$3 syaw=$4 gx=$5 gy=$6; shift 6
  if [ -n "$CASES" ] && [[ " $CASES " != *" $name "* ]]; then return; fi   # CASES="a b": run only these
  roscore -p 11313 > "$OUT/$name.core.log" 2>&1 & local core=$!
  sleep 3
  roslaunch tron_nav tron_sim.launch place:=${PLACE:-lab} start:="[$sx, $sy, $syaw]" > "$OUT/$name.launch.log" 2>&1 & local l=$!
  sleep 6
  python3 "$HERE/tools/sim_scenario.py" --name "$name" --start $sx $sy $syaw --goal $gx $gy --timeout 150 "$@" \
      | tail -1 | tee -a "$OUT/sim_results.jsonl"
  kill -INT $l; sleep 3; kill $core; sleep 2
}

if [ "${PLACE:-lab}" = lab ]; then
# Lab (lab_1215V3, start = map origin). Free: start area, corridor along the top wall (y 0.2..0.8)
# to x 5.5, then the open area up-right. Pass = no collision, >= 0.10 m gap between the real body
# and anything, and SUCCEEDED (--may-stop: stopping in front of the obstacle is the right answer).
run_case straight_3m        0.0 0.0 0     2.9 0.6
run_case long_to_open_area  0.0 0.0 0     5.5 2.0
run_case chair_beside_path  0.0 0.0 0     2.9 0.6   --chair 1.5 -0.15 0
run_case chair_steps_in     0.0 0.0 0     2.9 0.6   --chair-ahead 1.0 3 --may-stop
run_case person_steps_in    0.0 0.0 0     2.9 0.6   --box-ahead 1.0 3 --box-size 0.35 --may-stop
run_case narrow_gap         0.0 0.0 0     2.9 0.6   --box 1.6 0.15 0 --may-stop
run_case turn_back          2.9 0.6 180   0.3 0.0
run_case goal_in_keepout    0.0 0.0 0     -4.0 -2.0 --may-stop
# 1.6.3: narrow lane like the lockers + chairs of 2026-12-16 (~0.85 m free), slalom between boxes,
# and backing out of a niche where the robot can neither go ahead nor turn. Szűk mód keeps >= 0.08 m.
LANE="2.6 0.35 0.45  3.2 0.50 0.45  3.8 0.70 0.45"
run_case lane_chairs_normal 1.2 0.3 15    4.3 1.4   --boxes $LANE --may-stop
run_case lane_chairs_tight  1.2 0.3 15    4.3 1.4   --boxes $LANE --mode tight --min-clear 0.08
SLALOM="5.2 0.85 0.35  6.3 1.95 0.35  7.3 1.2 0.35"     # ~1.1 m apart, alternating sides
run_case slalom_normal      4.4 1.3 0     7.8 2.0   --boxes $SLALOM --may-stop
run_case slalom_tight       4.4 1.3 0     7.8 2.0   --boxes $SLALOM --mode tight --min-clear 0.08
# niche: drive in (a box ahead, boxes on both sides, ~0.8 m wide), then a goal behind: turning is
# blocked, so it has to back out first.
run_case backout_niche      0.8 0.3 0     2.0 0.3   --boxes 2.7 0.3 0.3  2.15 0.8 0.2  2.15 -0.2 0.2 --then-goal 0.3 0.0 --mode tight --min-clear 0.08
fi
if [ "${PLACE:-lab}" = campus_v3 ]; then
# 1.6.7: Campus Heart V3 (real map Campus_heartV3, start = map origin, x = start heading).
# Open lane y -0.7..1.5 between the platform (y > 2.2) and the long block (y < -1) up to x ~10,
# then the open east part (x 18..28), the west corridor (x -5..-1, y -8..-4), the north side of
# the platform (y 7..9.5). x > 29.5 is outside the virtual walls.
run_case c_lane_east_9m     0.0 0.0 0     9.5 0.5
run_case c_far_east_24m     0.0 0.0 0     24.0 0.0
run_case c_around_platform  0.0 0.0 0     6.0 8.5
run_case c_west_corridor    0.0 0.0 0     -2.0 -5.0
run_case c_turn_back        9.5 0.5 180   0.5 0.0
run_case c_chair_beside     0.0 0.0 0     9.5 0.5   --chair 4.0 0.0 0
run_case c_person_steps_in  0.0 0.0 0     9.5 0.5   --box-ahead 1.5 3 --box-size 0.35 --may-stop
run_case c_goal_in_keepout  0.0 0.0 0     35.0 0.0  --may-stop
# 1.6.9: one goal across the atrium with the direct lane blocked (a row of boxes at x = 6 from the
# long block to the platform): it must find the way round the north side of the platform.
BLOCK="6.0 -0.75 0.5  6.0 -0.25 0.5  6.0 0.25 0.5  6.0 0.75 0.5  6.0 1.25 0.5  6.0 1.75 0.5"
run_case c_blocked_detour   0.0 0.0 0     24.0 0.0  --boxes $BLOCK --timeout 330
# 1.7.0: a person steps right in front of the robot (edge ~0.5 m from the LiDAR, inside the remembered
# blind band) and walks away after 4 s. On the real campus (2026-12-18) such remembered points kept
# the robot standing up to 30 s. It must drive on within 8 s. min-clear 0.05: the person steps in
# suddenly, the gap is not the robot's fault.
run_case c_person_leaves    0.0 0.0 0     9.5 0.5   --person-visit 0.75 6 4 --max-restart 8 --min-clear 0.05
fi
echo "results: $OUT/sim_results.jsonl"
python3 - "$OUT/sim_results.jsonl" <<'PY'
import json, sys
rows = [json.loads(l) for l in open(sys.argv[1]) if l.strip()]
for r in rows:
    print('%-20s %-6s %-10s pass=%-5s clear=%s coll=%d back=%s t=%s' % (r['name'], r.get('mode', ''), r.get('result'),
          r.get('pass'), r.get('min_clearance_m'), len(r.get('collisions', [])), r.get('backouts'), r.get('time_s')))
print('PASSED %d / %d' % (sum(1 for r in rows if r.get('pass')), len(rows)))
PY
