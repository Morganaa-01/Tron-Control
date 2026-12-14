# tron_nav: A→B navigation for TRON1 (wheel-foot, MID-360)

Scripts-only ROS Noetic package (no build). It runs on the robot's Jetson next to the LimX workspace.

| Part | What it does |
|---|---|
| `scripts/tron_scan_odom.py` | FAST-LIO `/Odometry` → 2D TF `odom→body` + `/tron/odom`. `/livox/lidar` → levelled obstacle scan `/tron/scan`. The floor is fitted on every scan; points 0.12–1.40 m above it count as obstacles. |
| `scripts/tron_localizer.py` | Scan-to-map matching on a likelihood field + FAST-LIO odometry → TF `map→odom`, `/tron/loc_status`. It starts from RViz *2D Pose Estimate*, or a whole-map search (`/tron/global_localize`). |
| `params/` | move_base settings: GlobalPlanner (`allow_unknown: false`, replans at 1 Hz) and DWA (max 0.3 m/s, forward only). The footprint is 0.64×0.56 m with 0.55 m inflation. |
| `launch/tron_nav.launch` | FAST-LIO + map_server + the two nodes + move_base. **Nothing moves the robot.** |
| `tools/start_bridge.sh` | The only motion path: `bridge/tron_cmd_bridge.py` in ros mode. It runs at 30 Hz with a 0.3 s watchdog and a 3 m fence, and allows motion only in WALK status while localized. |
| `tools/replay_test.sh` | Replays a bag offline on a separate ROS master (:11312). |
| `scripts/tron_guard.py` | Last safety layer `/cmd_vel_nav → /cmd_vel`: it cuts forward motion if the scan shows something in the box in front of the robot (footprint + 0.25 m, longer when faster), and zeroes everything if the scan is stale. |
| `scripts/tron_sim.py`, `launch/tron_sim.launch` | 2D home simulator with no robot and no Gazebo. It ray-casts a LiDAR on the map, moves the robot with the bridge's speed shaping, and drops a 0.4 m box where you click RViz *Publish Point*. |
| `tools/run_sim_tests.sh`, `tools/sim_scenario.py` | Automatic A→B cases in the simulator, written as JSON reports. |
| `tools/make_nav_map.py`, `places/*/keepout.yaml` | Planning map: fills the sparse free floor and adds **virtual walls**: an allowed-area polygon, wall segments and forbidden zones. |
| `rviz/tron_nav.rviz` | RViz for the Dell: *2D Pose Estimate* = A, *2D Nav Goal* = B. |

## Places (`place:=lab|campus`)
The navigation code is shared; each place is a folder `places/<id>/`:
`place.yaml` (name, start pose, fence, `real_robot`), `map.yaml/.pgm` (localization map),
`keepout.yaml` (virtual walls) and `nav.yaml/.pgm` (planning map built from the two:
`python3 tools/make_nav_map.py places/<id>/map.yaml places/<id>/keepout.yaml places/<id>/nav`).
Every launch file takes `place:=lab` (default) or `place:=campus`; TRON Control has a *Helyszín / Place* dropdown.
`campus` uses the Gazebo campus map, so it is sim-only (`real_robot: false`) until a real campus map is recorded.

## Start (lab)
1. TRON Control: clock check, then **Start LiDAR**. Do not start the LimX mapping or localization.
2. Robot: `bash ~/tron_ws/tron_nav/tools/start_nav.sh place:=lab`
3. Dell: `ROS_MASTER_URI=http://10.192.1.3:11311 rviz -d ~/tron_nav/tron_nav.rviz`
4. Check that the red obstacle points line up with the map walls. If they don't, use *2D Pose Estimate* at the robot's real position and heading.
5. Stand the robot up (remote: L1+△). Make sure a person is watching and the area is clear. Then on the robot: `bash ~/tron_ws/tron_nav/tools/start_bridge.sh`
6. *2D Nav Goal* = B. Stop: Ctrl+C in the bridge terminal (it sends zero), or use the remote's e-stop.

## Home simulation (Dell, no robot)
```bash
export ROS_PACKAGE_PATH=~/tron_ws:$ROS_PACKAGE_PATH
roslaunch tron_nav tron_sim.launch          # needs a roscore
rviz -d ~/tron_ws/tron_nav/rviz/tron_nav.rviz
```
In RViz, *2D Pose Estimate* is A (near the start 0.1, 0.2, heading +x), *2D Nav Goal* is B, and *Publish Point* drops a box.
To run the automatic cases: `bash ~/tron_ws/tron_nav/tools/run_sim_tests.sh`.

## Why not the LimX stack as is
* **MID-360 upside down.** This is by design: LimX code flips it with `transform_base_pose = diag(1,-1,-1)`. FAST-LIO's world frame is therefore z-down. Our nodes apply the same flip.
* **No match.** `fast_lio_localization_sc_qn` finds candidates with ScanContext, which skips the newest 30 keys (`NUM_EXCLUDE_RECENT = 30`). A room-sized map has fewer keyframes (ours: 20), so it never matches and never publishes a correction.
* **Height band.** The LimX `pointcloud_to_laserscan` band is −0.2…1.5 m in the sensor frame. The sensor is about 0.95 m above the floor, so only things taller than about 0.75 m were obstacles.
* **Bridge.** LimX nav uses `max_vel_x` 2.0 and a velocity bridge with no timeout. We use our own bridge.
