#!/bin/bash
# Offline check on the robot: replay a recorded bag through FAST-LIO + tron_nav
# on a separate ROS master (:11312). Nothing is sent to the robot's motors.
# usage: bash replay_test.sh BAG [nav]
BAG=${1:?bag}
WHAT=${2:-localize}
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel_isolated/setup.bash
export ROS_PACKAGE_PATH=$HOME/tron_ws:$ROS_PACKAGE_PATH
export ROS_MASTER_URI=http://localhost:11312
export ROS_HOSTNAME=localhost
OUT=~/tron_nav_replay/$(date +%H%M%S); mkdir -p $OUT
roscore -p 11312 > $OUT/core.log 2>&1 & CORE=$!
sleep 4
rosparam set use_sim_time true
roslaunch tron_nav tron_$WHAT.launch > $OUT/launch.log 2>&1 & L=$!
sleep 8
rosbag record -O $OUT/out.bag /tron/scan /tron/odom /tron/loc_status /tron/pose /tron/floor_height /tf /move_base/GlobalPlanner/plan /move_base/DWAPlannerROS/local_plan /move_base/status /cmd_vel __name:=rec > $OUT/rec.log 2>&1 & REC=$!
sleep 2
( sleep ${GLOBAL_AT:-6}; rostopic pub -1 /tron/global_localize std_msgs/Empty "{}" >/dev/null 2>&1 ) &
if [ "$WHAT" = nav ]; then
  ( sleep ${GOAL_AT:-14}; rostopic pub -1 /move_base_simple/goal geometry_msgs/PoseStamped \
    "{header: {frame_id: map}, pose: {position: {x: ${GOAL_X:-2.0}, y: ${GOAL_Y:-0.3}}, orientation: {w: 1.0}}}" >/dev/null 2>&1 ) &
fi
rosbag play --clock -q ${PLAY_ARGS} "$BAG" --topics /livox/lidar /livox/imu > $OUT/play.log 2>&1
sleep 3
kill -INT $REC; sleep 2; kill -INT $L; sleep 4; kill $CORE
echo DONE $OUT
