#!/bin/bash
# The ONLY thing that lets move_base move TRON1. Start it when a person watches the robot,
# the area is clear, the robot stands in walk mode and is localized in RViz.
# Stop: Ctrl+C (sends zero), or the remote's e-stop.
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel_isolated/setup.bash
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://10.192.1.3:11311}
export ROS_IP=${ROS_IP:-10.192.1.3}
cd ~/tron_bridge
# Navigation settings: max 0.3 m/s (= the robot's start threshold, so min-x = max-x), 0.5 rad/s,
# 3 m fence re-centred per goal (radius goal distance + FENCE_MARGIN, max FENCE_MAX; defaults 1.5 m / 8 m,
# the place.yaml can raise them, e.g. Campus Heart V3: 8 m / 40 m), motion only while localized,
# walk-mode request only if the robot already walks. All limits are explained in tron_cmd_bridge.py.
exec python3 tron_cmd_bridge.py ros --topic /cmd_vel \
  --max-x ${MAX_X:-0.3} --min-x ${MIN_X:-0.3} --deadband-x ${DEADBAND_X:-0.12} \
  --max-z ${MAX_Z:-0.5} --min-z ${MIN_Z:-0.0} \
  --fence ${FENCE:-3} --fence-per-goal --fence-max ${FENCE_MAX:-8} --fence-margin ${FENCE_MARGIN:-1.5} --require-localized --walk-mode-first "$@"
