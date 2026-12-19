# TRON1 navigation – handoff (state of 2026-12-15 evening, TRON Control 1.6.2)

Written so that a new Claude session (or person) with no memory can continue. Read
`CLAUDE.md` first (rules). Newest lab notes: `docs/NOTES_2026-12-15_lab.md`.

## 1. Goal and status
Goal: TRON1 drives autonomously A→B in the lab, later on campus ("Campus Heart"); the demo must be
runnable by the professor from the TRON Control GUI (`BEMUTATO_HU.txt`) without Claude.
**Everything must also work on campus (Campus Heart) → no floor tape / lab-only tricks;
every fix is checked against the campus too (Morgana, confirmed again 2026-12-15 18:43).**

Status 2026-12-15 evening, **TRON Control 1.6.2** (branch `tron-control-1.6.2`, tag `v1.6.2`,
installed on the Dell as `~/.local/share/tron-control-1.6.2`):
- Lab map **V3** (`lab_1215V3`) in `places/lab`; localization with 2D Pose Estimate: score ~0.78.
- 1.6.2 live test 17:54–18:13: 0 collisions; goals of ~1.7 m and ~7 m reached, first goal drove
  ~4.6 m before being replaced; 4 goals ABORTED in tight spots (stops instead of squeezing past);
  ~46 guard stops. Details: `docs/NOTES_2026-12-15_lab.md` (evening), `docs/logs_2026-12-15/*tc162*`.
- Main open problem: the lab is narrow and full of chairs → with the 1.6.2 safety gap the robot
  often stops / gives up. See §7.

### What each version changed (all on their own branches; `main` is untouched)
| Version | Main changes |
|---|---|
| 1.5.9 | first real autonomous A→B (12:10), bridge localization gate fix |
| 1.6.0 | per-goal fence (goal distance + 1.5 m, 3–8 m), DRIFT warning, ⑥ cleans leftovers on the robot, guard blind-zone memory after the 13:29 chair incident |
| 1.6.1 | ⌂ Kezdőpont button, ④ keeps a good pose (`KEPT` instead of dropping on `AMBIGUOUS`), tracking jump 0.20 m, costmap transform tolerance 0.8 s, navigation no longer writes 8 GB `scans.pcd`, "Mi történik most?" live panel, clean close |
| 1.6.2 | keep a gap: obstacle scan from 0.06 m (`/tron/scan_obs`), `tron_scan_memory` keeps obstacles in the 0.45 m blind zone (`/tron/scan_nav` → costmaps), footprint padding 0.05, inflation 0.70 / scaling 3.0, DWA occdist 0.1, guard checks footprint + 0.04 m along the commanded arc (front + sides) and blocks turning only if a corner would touch; FOREIGN MOTION lock (> 0.4 m/s without nav command → goal cancelled, motion locked, GUI bell); rosbag "black box" per nav session (`~/.local/state/tron-control/nav_recordings`, 100 MB × 5); no floor tape: 2D Pose Estimate merges 3 scans, ④ merges 5; Kezdőpont = mapping start only |
| 1.6.3 | **Normál / Szűk** navigation mode (GUI switch, runtime: `tron_mode.py` + `nav_modes.py` → move_base dynamic_reconfigure; guard limits follow `/tron/nav_mode`); Szűk = padding 0.03, inflation 0.55/5.0, guard margin 0.03, front 0.65 m, turn ≤ 0.4 rad/s (≥ ~0.08 m real gap); guard **backs out** 0.25 m at 0.3 m/s when neither forward nor turning is allowed for 3 s and the rear is clear (max 2 per attempt; **never tested on the real robot yet**); robot-vacuum style **pop-ups + offline sounds** (reached, no path, stuck 8 s, cannot turn 5 s, backing out, lost, battery 25 %/20 %, foreign motion, drift, fence, mode failed); bridge `BATTERY LOW` |
| 1.6.4 | every 1.6.3 text in Hungarian AND English (language switch); pop-ups always show both languages (chosen one large, the other below) |
| 1.6.5 | clean-up only: uniform formatting (black), every file/class/function documented, one translation table in `tron_control.py`, `docs/CODE_GUIDE.md`. Behaviour, safety limits and UI texts unchanged (code proven identical to 1.6.4 apart from the version number) |
| 1.6.6 | Campus Heart Gazebo only (professor's request): **virtual walls shown green** (Gazebo loads a copy of the world with only the `virtual_wall_*` materials changed; the original file, its SHA-256 gate and the map stay as they were) and an **animated walking person** (Gazebo actor `walk.dae`, moved by `sim/walker_actor_plugin.cc` → `libtron_walker_actor.so`, built by `install.sh`; the LiDARs still see the same invisible 1.7 m cylinder; no plugin → old orange cylinder). Robot code unchanged |
| 1.6.7 | new place **`campus_v3` ("Campus Heart V3")**: first real TRON1 map of the Campus Heart atrium (Campus_heartV3, 2026-12-18 13:40, 51×35 m, 5 cm, floor tilt 4.1° levelled). People trails (arc, X, dotted curve) erased from `map_solid`; `map.yaml` = outline for the localizer; keepout = first estimate (just outside the real walls, cut at x = 29.5 and along the north wall); ~300 m² reachable from the start with 0.35 m clearance. Not yet driven or sim-tested. Code unchanged |
| 1.6.8 | **goal approach fix** (tron_guard): in the last 0.7 m DWA crawled at ~0.07 m/s, below the bridge dead band 0.12 → robot stood 0.3–0.6 m short until move_base aborted ("oscillating"). Now within 0.7 m the guard aims at the goal (turn in place if > 30° off, until < 10°) and, facing it, crawls at ≥ `goal_creep` 0.15 (bridge lifts to 0.3); obstacle checks unchanged. Second "stop all" with everything already stopped no longer shows the false `Cannot verify robot state` error (checks master down + no ROS process, fail closed). Sim 2026-12-18 (local docker build of navigation): campus_v3 8/8, lab 12/13 (slalom_tight fails as in 1.6.3) — `docs/sim_results_2026-12-18_tc168_*.jsonl` |
| 1.6.9 | **one goal across the whole Campus Heart + detour around a blocked way**: per-place fence (`fence_margin`, `fence_max` in place.yaml; campus_v3 = goal + 8 m, max 40 m; lab stays 8 m; bridge hard ceiling 40 m / margin 8 m), misleading fence text fixed (HU+EN). Global costmap `raytrace_range` 3.0 (= obstacle_range): a seen blocked passage is no longer forgotten when the robot turns away (plan flipped back and forth, robot turned in place for minutes). tron_guard: mid-path DWA crawl (< `goal_creep`) is lifted to `goal_creep` when the path is within 25°, or turned in place when it is 25–60° off (the crawl was below the bridge dead band → standstill); blind-zone memory race fixed. New sim case `c_blocked_detour` (wall of boxes across the straight way to a 24 m goal). Sim 2026-12-18: campus_v3 9/9 (detour 125 s, 36 m), lab 12/13 (slalom_tight as before) — `docs/sim_results_2026-12-18_tc169_*.jsonl` |
| 1.7.0 | **faster on Campus Heart (Morgana: "gyorsabban kerülje ki az akadályokat", campus only from now on)**. Real-robot analysis of the 1.6.9 campus run 2026-12-18 16:52–17:05 (`data_campus/run_1218_169` on the MSI): (1) a person who stepped close and walked off stayed in the blind-zone memory for up to 30 s (points at 0.45–0.50 m are still visible to the LiDAR but were kept as 'blind'); guard said obstacle ahead / too close to turn and the robot stood ~85 s in total. Now a remembered point that the LiDAR can see (≥ 0.47 m) and whose live beam is free is dropped at once (`seen_free` in tron_scan_memory.py, used by scan_memory and tron_guard). (2) 17:00:44 tron_guard crashed (`self.plan` replaced by another thread while read: shapes 776 vs 773); a rospy.Timer exception kills the timer, the guard went silent, bridge watchdog stopped the robot for 1.5 min. Now heading_error reads a local copy and `safe_tick` publishes zero on any error and keeps running. Speed cap, front stop, watchdog unchanged. New sim case `c_person_leaves` (person 0.5 m in front, walks off after 4 s, must restart within 8 s). Blind-zone memory kept 5 s instead of 30 s (Morgana; a blind point no longer lives memory_s 10 s either). Sim 2026-12-18 campus_v3 10/10 (restart after person leaves 2.9 s), lab not run (campus only now) — `docs/sim_results_2026-12-18_tc170_campus_v3.jsonl` |
| 1.7.1 | **Gazebo world from the real Campus Heart V3 map** (Morgana 2026-12-19: "A gazebo szimulációhoz készítsd el kérlek a V3 campus mappat is"). `sim/campus_v3/make_v3_world.py` turns `places/campus_v3` (map_solid = real obstacles, people trails erased; nav = + virtual walls) into `sim/campus_v3/world/CampusHeart_V3.world`: box collisions merged into rectangles (two heights: ≤0.5 m low, else 1.5 m), visual STL meshes per height band with the real heights from the levelled Campus_heartV3 point cloud (MSI `data_campus/v3_render/v3_ds.npy`, 4 cm, ceiling cut at 2.4 m, 15 cm max filter), green `virtual_wall_v3`, grey floor, own light (no model://sun). World frame = V3 map frame, robot spawns at (0,0,0) = mapping start. `campus_v3_map.pgm/.yaml` (for campus_nav.py) is made from the same cells as the boxes (test_171 checks). Gazebo tab: world choice V3 / old (remembered in config), V3 walker default route x=14 m; campus_nav.launch takes `map:=`. Docker Gazebo 11: loads in 7 s, RTF 1.0 with two 720-ray lasers; laser vs map median 4–6 cm (low 0.5 m boxes are not seen at 0.8 m, as on the real robot). Not yet run with the LimX robot model on the Dell. Robot/bridge code unchanged. |

1.6.3 sim (2026-12-16, 13 cases, `docs/sim_results_2026-12-16_tc163.jsonl`): 12/13 pass. The old 8 still
pass. New: locker+chairs lane (~0.85 m) **Normál: stops safely (ABORTED), Szűk: SUCCEEDED**, gap 0.10 m;
niche → out: SUCCEEDED; slalom (3 boxes ~1.1 m apart) Normál: stops safely after 4 back-outs;
**slalom Szűk FAILS**: past 2 boxes, then the safety footprint (not the body, real gap 0.07 m) touched
box 2 while turning, then oscillation abort → open item for 1.6.4. Note: boxes dropped inside the
0.45 m blind zone are invisible in the sim (and on the robot) – cases must drive up to obstacles.

1.6.2 sim (lab V3, 8 cases, `docs/sim_results_2026-12-15_tc162.jsonl`): 8/8 pass, 0 collisions,
min gap real body ↔ obstacle 0.154 m (chair legs beside the path), sudden chair/person at 1 m →
stops ~0.8 m before it (ABORTED by design), narrow gap → stops instead of squeezing.

## 2. Hardware and network
| Machine | Role | Access |
|---|---|---|
| MSI (Windows 11) | development, GitHub (`gh` logged in as Morganaa-01) | repo clone `C:\Users\MSI\Pictures\Tron\repo` |
| Dell (Ubuntu 20.04, ROS Noetic, user `dell`) | runs TRON Control, RViz, simulation | UTP cable from MSI, static link: **`ssh dell@192.168.77.1`** (key login; since 2026-12-15 evening). Older link-local route: `ssh -b 169.254.254.253 dell@169.254.191.141`. On the robot wifi the Dell is 10.192.1.214 |
| TRON1 Jetson (user `guest`) | LiDAR, FAST-LIO, our navigation, bridge | from the Dell: `ssh -i ~/.ssh/tron_control_ed25519 guest@10.192.1.3` (key login) |
| TRON1 motion host 10.192.1.2 | LimX controller; WebSocket `ws://10.192.1.2:5000` | used only by the bridge |

- The robot is reachable only when the Dell is on the robot's wifi **TRON1_441-5G** (saved
  NetworkManager connection). On that wifi there is no internet. Normally the Dell is on Savonia-guest.
- Read-only ROS from the Dell while the robot runs: `source /opt/ros/noetic/setup.bash;
  export ROS_MASTER_URI=http://10.192.1.3:11311 ROS_IP=10.192.1.214` (rostopic echo, tf_echo).
- GUI logs on the Dell: `~/.local/state/tron-control/` (`session_*`, `navigation_*`,
  `nav_nav_*` = robot-side launch output, `nav_bridge_*` = every bridge decision).
- Dell GUI from ssh: `DISPLAY=:1 XAUTHORITY=/run/user/1000/gdm/Xauthority`. Headless tests: `xvfb-run`.
- ROS master for the robot: `10.192.1.3:11311` (started by TRON Control). Sim master ports: 11313
  (sim tests), 11323 (Navigation tab sim mode).
- Robot quirks:
  - **Clock resets to 1970 on every boot** (also after a battery swap) → TRON Control Robot tab
    ① then "Óra szinkronizálása" (asks the password in a terminal). A reboot also clears `/tmp`.
  - Battery below ~20 % → the robot sits down by itself and its wifi drops. Test with ≥50 %.
  - The motion host clock is ~+234 s off; the bridge stamps requests in the motion-host clock.
  - Forward speed below ~0.3 m/s does not move the robot (start threshold); turning starts
    between 0.15 and 0.3 rad/s (0.3 and 0.5 rad/s are tracked accurately, measured 2026-12-15).
  - After turning, the balance controller can lose its zero and the robot slowly rolls while
    commanded zero → sit down, zero calibration, stand up (bridge logs `DRIFT`, GUI shows it).
    Note: driving with the remote while navigation runs ALSO triggers `DRIFT` and (1.6.2)
    `FOREIGN MOTION`, because the bridge sees motion it did not command.
  - Robot geometry (URDF `~/limx_ws/src/tron1-robot-description/pointfoot/WF_TRON1A/urdf/robot.urdf`
    on the robot): wheels r 0.127 at y ±0.155, base box 0.27×0.26×0.19, knees reach y ±0.22 →
    real half width ~0.20–0.22 m. Planning footprint ±0.32 × ±0.28 (+0.05 padding).
  - Floor noise in the levelled scan (measured 2026-12-15, robot sitting): −0.02…+0.01 m.
  - Glass walls / glass doors are invisible to the LiDAR → they must be in the keepout polygon.
- Remote (LimX quick start): L1+R1 zero calibration (robot lifted), L1+○ prepare, L1+△ walk,
  L1+X squat, both sticks pressed = e-stop. R1+Right = remote-control mode (blue light).
  Avoid R1+Left (developer mode, no controller).
- LiDAR: Livox MID-360, mounted **upside down by design** (LimX applies diag(1,-1,-1)); nothing
  closer than ~0.45 m is reported (blind zone). There is no 180° heading error (checked 2026-12-15).

## 3. Software architecture
```
Livox /livox/lidar ─► FAST-LIO (laserMapping, odometry)
                   └► tron_scan_odom.py ─► /tron/odom, /tron/scan (levelled, 0.12–1.40 m, for localization)
                                        └► /tron/scan_obs (0.06–1.40 m, obstacles)  [1.6.2]
/tron/scan_obs ─► tron_scan_memory.py ─► /tron/scan_nav (+ remembered blind-zone points) ─► costmaps [1.6.2]
/tron/scan + map  ─► tron_localizer.py ─► TF map→odom, /tron/loc_status (JSON), /tron/pose, /tron/loc_marker
move_base (GlobalPlanner + DWA, max 0.3 m/s) ─► /cmd_vel_nav ─► tron_guard.py (reads /tron/scan_obs) ─► /cmd_vel
/cmd_vel ─► bridge/tron_cmd_bridge.py (ros mode) ─► WebSocket request_twist to the motion host
```
- **Localizer**: likelihood-field scan matching on the place's `map.yaml` (outline-only map: occupied
  cells next to free floor; solid furniture blobs made every pose score ~1.0); 2D Pose Estimate
  searches ±0.7 m/±25°; ⌂ Kezdőpont sends the place's `start` with sigma 0.15 m / 7.5° → search
  ±0.3 m/±15° (window from the /initialpose covariance). ④ global search over the whole map:
  refuses when several places look alike (`AMBIGUOUS`) **unless already localized** – then the
  current pose is kept (`KEPT: …`, `decide_global()`). Tracking accepts corrections up to
  `~max_jump` 0.20 m. min_score 0.55, track_score 0.50.
- **Guard** (last safety layer, 1.6.2): moves the footprint + `~margin` 0.04 m along the commanded
  arc for 1.4 s (at least 0.3 m/s, the robot's real minimum) and cuts forward motion on any hit, plus
  a front band up to 0.8 m; turning in place is blocked only when a corner would touch within 1 s;
  remembers obstacles that vanish into the blind zone (30 s); needs 1 s clear before moving again;
  turns in place when the path is >60° off the heading. Publishes `/tron/guard` (latched).
- **Bridge**: 30 Hz, 0.3 s watchdog, clamps x ≤ 0.3 m/s, z ≤ 0.5 rad/s, y = 0, lifts small forward
  commands to 0.3 m/s; motion only in WALK, fresh status, localized; per-goal **fence** (radius =
  goal distance + 1.5 m, 3–8 m, re-centred on each new goal; once tripped motion is locked until
  a new goal); **FOREIGN MOTION** (1.6.2): odometry speed > 0.4 m/s for 0.5 s → zero, locked until
  a new goal, the GUI cancels the goal. Tests: `python3 bridge/test_bridge.py`.
- **Places** backups in `places/lab`: `*_V2` (lab_1215V2), `*_20261215` (lab_1215, solid furniture),
  `*_20261214` (first map), current = V3. Only in Dell scratch copies (`~/tron_scratch/sim160*/`):
  `nav_V3a`/`keepout_V3a` (V3 before the 16:12 keepout fix) and `nav_pre_clear_1552`. The V3 keepout
  polygon is a **first estimate** (left edge moved 0.3 m at 16:12) – check it in RViz.
- **Places** (`tron_nav/places/<name>/place.yaml`): map (localization), nav (planning, with
  keepout walls), keepout.yaml, start pose, fence. `lab` = real robot; `campus` = Gazebo map, sim only.

## 4. TRON Control versions and git
- Repo: https://github.com/Morganaa-01/Tron-Control (public, so the instructor can see it).
- `main` = 1.5.7 era, untouched since. Version branches: `tron-control-1.5.8`, `-1.5.9`,
  `tron-control-1.6.0`, `tron-control-1.6.1`, **`tron-control-1.6.2` (current)**; tags v1.5.6–v1.6.2. `lab-tron1-nav` = lab navigation line,
  `campus-heart` = campus map work; keep them separate.
- Dell installs side by side: `~/.local/share/tron-control-<ver>` (1.5.7 … 1.6.2) with desktop icons. **Use 1.6.2.**
  Source copy used for install: `~/tron_control_162_src` (`bash install.sh`; `TRON_NO_LAUNCH=1` over ssh).
- Robot copies: `~/tron_ws/tron_nav` (ROS_PACKAGE_PATH=~/tron_ws), bridge `~/tron_bridge`. The
  Navigation tab button ① copies tron_nav + bridge from the Dell install to the robot and runs the
  bridge tests.
- Line endings: files written on Windows may be CRLF; convert to LF before using them on Linux.

## 5. Lab procedure (what Morgana does)
1. Dell on wifi TRON1_441-5G. TRON Control 1.6.2. Robot standing anywhere free on the map, nobody within 2 m.
2. Robot tab: ① Kapcsolat (and Óra szinkronizálása after any reboot), ② ROS központ, ③ LiDAR.
3. Navigation tab: Helyszín = Labor; ① (only if code changed), ② Navigáció, ③ RViz,
   2D Pose Estimate in RViz: click where the robot stands, drag towards where it faces (±0.5 m,
   ±20° is enough). ⌂ Kezdőpont only if the robot stands where mapping started; ④ only as a check.
   Before localizing: robot STANDING (sitting → the scan sees only < 1 m → NO MATCH), people ≥ 2 m away. RViz marker: green "OK 0.xx" =
   localized, red "LOST" = do not send goals. "Mi történik most?" shows every stage live.
4. Robot standing (WALK), remote in hand, ⑤ Mozgás engedélyezése, then 2D Nav Goal in RViz.
   Put goals in the middle of free (white) space, ≥ 0.5 m from walls/chairs. Using the remote
   during a goal cancels it (FOREIGN MOTION) – that is intended; send a new goal afterwards.
   Consecutive goals are allowed. ■ ÁLLJ cancels the goal and stops the bridge.
5. End: ⑥ Navigáció leállítása (also cleans leftovers on the robot), then close the app
   (1.6.1: closing asks once and stops everything the app started; mapping must be saved first).
Mapping (Robot tab): name the map, robot standing still, ④ Térképezés (5 s countdown), drive slowly
with the remote along the walls, return to the start, ⑥ Leállítás és mentés, ⑦ Másolás.
Then `map_from_pcd.py` → `make_nav_map.py` with a keepout polygon → `places/<name>/`.

## 6. Results and logs
- 2026-12-14: first supervised pulses, FAST-LIO maps, tron_nav in sim (`docs/NOTES_2026-12-14_lab.md`).
- 2026-12-15: whole day in `docs/NOTES_2026-12-15_lab.md` (timeline), logs in `docs/logs_2026-12-15/`
  (`*tc161*` = 1.6.1 test 16:50–17:08, `*tc162*` = 1.6.2 test 17:54–18:13; bridge logs without
  the per-message JSON/odometry lines), sim results `docs/sim_results_2026-12-15_tc158.jsonl` and
  `docs/sim_results_2026-12-15_tc162.jsonl`.
- Incidents: 13:29 chair pushed in front entered the blind zone (→ 1.6.0 guard memory);
  ~17:01 the wheel touched a chair leg while slowly passing (→ 1.6.2 low obstacles + blind memory
  for the costmap + bigger gap).
- Rosbag recordings of each 1.6.2 navigation session stay on the Dell
  (`~/.local/state/tron-control/nav_recordings`, never in git). 17:57 session ≈ 35 MB / 16 min.

## 7. Open problems and next steps (priority order)
1. **Narrow lab → frequent stops / ABORTED** with the 1.6.2 gap (live: 4 of 7 goals aborted, the
   LiDAR saw unmapped objects 0.42–0.45 m from the robot, at x 4.6–5.3, y 1.4–1.6). Options: tidy the
   area, demo goals only in the open part, a "tight mode" with a smaller margin only at ≤ 0.15 m/s
   (the robot cannot go slower than 0.3 m/s, so this needs care), or a recovery that backs out.
2. **④ (whole-map search) still weak in the cluttered lab** (AMBIGUOUS). Default is 2D Pose Estimate.
   Idea: remember the last good pose on the Dell and offer it at the next start.
3. **Campus Heart**: real map and tests pending (ceremony on 2026-12-15, robot could not go there).
   `campus` place is a Gazebo map, sim only.
4. ~~FOREIGN MOTION alarms 18:00–18:09~~ **resolved:** Morgana confirmed (18:29) she drove the robot
   with the remote between goals; the alarms (and the DRIFT lines after them) are the intended
   reaction, not a calibration fault. Her video `video_2026-12-15_18-11-52.mp4` (MSI, 2 min 11 s,
   not in git) shows the robot remote-driven past chairs right after the test; the log has no goals then.
5. Glass walls invisible to the LiDAR → keepout; check the V3 keepout polygon in RViz.
6. Leftover FAST-LIO archives on the robot: `~/…/FAST_LIO/PCD/archived_scans_20261215_1523` (8.2 GB)
   and `_1552` (1.0 GB). Morgana 2026-12-15 18:43: **keep them for now, do not delete**; ask again
   when robot disk space matters.
7. GUI: show the guard state (why it stops) more clearly; `map_from_pcd.py --outline` option.
8. Optional: OBS on the Dell needs internet + her sudo; the built-in recorder works.
