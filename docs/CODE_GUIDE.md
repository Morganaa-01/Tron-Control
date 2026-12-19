# TRON Control – code guide (1.7.1)

A map of the code: what each part does, how the parts talk to each other, and where the safety
rules live. Every Python file starts with a docstring that explains the file in more detail, and
every class and function has its own docstring (checked by `test_171.py`).

## 1. The big picture

```
 Dell laptop (Ubuntu 20.04)                     TRON1 robot (Jetson 10.192.1.3)            LimX motion host
 ──────────────────────────                     ──────────────────────────────            (10.192.1.2)
 tron_control.py  (GUI, Tkinter)  ── ssh ──►   Livox driver  → /livox/lidar, /livox/imu
   ├ Robot • mapping tab                         FAST-LIO      → /Odometry
   ├ Navigation • A→B tab (nav_panel.py)         tron_nav (ROS package):
   │    └ tron_nav/tools/nav_status.py ◄─ ROS ─►   tron_scan_odom  → TF odom→body, /tron/scan, /tron/scan_obs
   ├ Data • checks tab                             tron_localizer  → TF map→odom, /tron/loc_status
   └ Simulation • Gazebo tab                       move_base       → /cmd_vel_nav
                                                   tron_scan_memory→ /tron/scan_nav (costmaps)
 RViz (A = 2D Pose Estimate, B = 2D Nav Goal)      tron_guard      → /cmd_vel
                                                 bridge/tron_cmd_bridge.py ── WebSocket ──►  request_twist
```

Only `bridge/tron_cmd_bridge.py` can move the robot. It is started by the Navigation tab button
⑤ (`tron_nav/tools/start_bridge.sh`), after a safety checklist dialog.

## 2. Safety layers (outermost first)

| Layer | File | What it does |
|---|---|---|
| Operator | Navigation tab | ⑤ needs navigation running, a localized robot and a yes to the safety checklist; ■ STOP cancels the goal and stops the bridge |
| Virtual walls | `tron_nav/tools/make_nav_map.py`, `places/*/keepout.yaml` | the planner never plans outside the allowed area |
| Planner | `tron_nav/params/*.yaml`, `scripts/nav_modes.py` | footprint + padding + inflation keep a gap (Normal ≥ 10 cm, Tight ≥ 8 cm) |
| Blind-zone memory | `scripts/tron_scan_memory.py` | obstacles that vanish inside the 0.45 m LiDAR blind zone stay in the costmap |
| Guard | `scripts/tron_guard.py` | cuts forward motion / turning if the footprint along the commanded arc would touch something; backs out when fully stuck |
| Bridge | `bridge/tron_cmd_bridge.py` | max 0.3 m/s in navigation (hard ceiling 0.5), 0.3 s watchdog, moves only in WALK and only while localized, per-goal fence, foreign-motion lock, zero on every exit |
| Remote | LimX remote control | final emergency stop (both sticks) |

## 3. Files

| File | Runs on | Purpose |
|---|---|---|
| `tron_control.py` | Dell | the GUI: robot start-up, mapping, copying maps, data checks, Gazebo |
| `nav_panel.py` | Dell | the Navigation • A→B tab |
| `bridge/tron_cmd_bridge.py` | robot | the only motion sender (see the table above) |
| `bridge/livox_live_view.py` | robot | live LiDAR picture for RViz without mapping |
| `tron_nav/scripts/tron_scan_odom.py` | robot | FAST-LIO pose → 2D odometry; LiDAR → levelled 2D scans |
| `tron_nav/scripts/tron_localizer.py` | robot | 2D localization on the map (likelihood field) |
| `tron_nav/scripts/tron_scan_memory.py` | robot | blind-zone memory for the costmaps |
| `tron_nav/scripts/tron_guard.py` | robot | last check of every planner command |
| `tron_nav/scripts/tron_mode.py`, `nav_modes.py` | robot | Normal / Tight mode switch |
| `tron_nav/scripts/tron_sim.py` | Dell | 2D simulator (replaces robot, LiDAR and bridge) |
| `tron_nav/tools/nav_status.py` | Dell | JSON bridge between ROS and the Navigation tab |
| `tron_nav/tools/sim_scenario.py`, `run_sim_tests.sh` | Dell | automatic A→B tests in the simulator |
| `tron_nav/tools/make_nav_map.py`, `svg_walls_to_keepout.py` | Dell | planning map with virtual walls |
| `map_from_pcd.py` | Dell | FAST-LIO point cloud → 2D map |
| `campus_nav.py`, `make_campus_map.py`, `walker.py`, `local_tools.py` | Dell | Campus Heart Gazebo simulation |
| `sim/campus_v3/make_v3_world.py` → `sim/campus_v3/world/` | build (cloud) / Dell | Gazebo world + campus_nav map from the real Campus Heart V3 map (1.7.1) |
| `clock_sync.py`, `robot_probe.py`, `setup_ssh.sh` | Dell | robot clock, read-only survey, ssh key set-up |

## 4. Conventions

- UI texts are written in Hungarian; the English text of every one is in `TRANSLATIONS`
  (`tron_control.py`) or `TEXTS_EN` (`nav_panel.py`).
- Code comments and docstrings are in English.
- Button status texts start with a symbol that also sets the colour: `…` running, `●` OK,
  `!` error, `○` stopped, `↗` opened.
- Worker threads never touch Tk widgets: they send events (`App.emit`, `root.after`).
- Every release gets a new version number and its own branch (`tron-control-X.Y.Z`); `install.sh`
  installs it next to the older versions.

## 5. Tests

- `python3 -m pytest test_*.py` (GUI logic, maps, navigation helpers; needs python3-tk, numpy)
- `python3 bridge/test_bridge.py` (bridge safety rules; also run on the robot by ①)
- `bash tron_nav/tools/run_sim_tests.sh` (A→B cases in the 2D simulator; Dell with ROS Noetic)
