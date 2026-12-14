#!/bin/bash
# Start TRON1 navigation on the robot (Jetson). Needs the Livox driver running
# (TRON Control "Start LiDAR"). Does NOT move the robot: motion needs start_bridge.sh.
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel_isolated/setup.bash
export ROS_PACKAGE_PATH=$HOME/tron_ws:$ROS_PACKAGE_PATH
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://10.192.1.3:11311}
export ROS_IP=${ROS_IP:-10.192.1.3}
if pgrep -f "fast_lio_localization_sc_qn run.launch" >/dev/null || pgrep -f "fast_lio_sam_sc_qn run.launch" >/dev/null; then
  echo "LimX localization/mapping is running: it publishes its own TF and FAST-LIO. Stop it first." >&2
  exit 1
fi
mkdir -p ~/tron_nav_logs
exec roslaunch tron_nav tron_nav.launch "$@" 2>&1 | tee ~/tron_nav_logs/nav_$(date +%Y%m%d_%H%M%S).log
