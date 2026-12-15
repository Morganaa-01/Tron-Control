# TRON1 navigation – handoff (state of 2026-12-15 evening, TRON Control 1.6.2)

Written so that a new Claude session (or person) with no memory can continue. Read
`CLAUDE.md` first (rules). Newest lab notes: `docs/NOTES_2026-12-15_lab.md`.

## 1. Goal and status in one paragraph
Goal: TRON1 drives autonomously A→B in the lab, later on campus; demo runnable by the professor
from the TRON Control GUI. Status (2026-12-15 evening): **first real autonomous runs work in the lab** –
a 3 m A→B at 12:10, then **4 goals in a row (2–6 m) with in-place turns** at 13:26–13:28.
Afternoon: the lab was re-mapped (`lab_1215V3`, nobody near the robot); localization uses an
**outline-only** map (score ~0.78 at the start mark), planning uses the solid map. TRON Control
**1.6.1** adds the ⌂ Kezdőpont button, a ④ that never throws away a good pose, a live
"Mi történik most?" panel and a clean close. Open problems: ④ (whole-map search) is still ambiguous
in the cluttered lab (use Kezdőpont), sudden obstacles make the robot stop and give up instead of
detouring, the lab's free corridors are narrow.

**1.6.2** (after the 1.6.1 live test, where the robot touched a chair leg with its wheel while
slowly passing it): obstacle scan `/tron/scan_obs` from 0.06 m (floor noise measured -0.02..+0.01 m),
`tron_scan_memory` keeps obstacles that enter the LiDAR's 0.45 m blind zone (the costmap used to
CLEAR them: an empty beam is ray-traced as free) and publishes `/tron/scan_nav` for the costmaps,
footprint padding 0.05, inflation 0.70 / scaling 3.0, DWA occdist 0.1, guard checks the footprint
+ 0.04 m along the commanded arc (front and sides) and only blocks turning when the corners would
touch. Bridge locks motion and the GUI cancels the goal when the robot moves > 0.4 m/s (remote or
by itself). Each navigation session is recorded (rosbag, <= 500 MB) in
`~/.local/state/tron-control/nav_recordings` on the Dell. No floor tape: 2D Pose Estimate with
3 merged scans (④: 5 merged scans); the Kezdőpont button only fits where mapping started.
Sim (lab V3, 8 cases incl. chair legs beside the path, chair / person stepping in, narrow gap):
0 collisions, min gap real body - obstacle >= 0.10 m (see `run_sim_tests.sh`).

## 2. Hardware and network
| Machine | Role | Access |
|---|---|---|
| MSI (Windows 11) | development, GitHub (`gh` logged in as Morganaa-01) | repo clone `C:\Users\MSI\Pictures\Tron\repo` |
| Dell (Ubuntu 20.04, ROS Noetic, user `dell`) | runs TRON Control, RViz, simulation | UTP cable from MSI: `ssh -b 169.254.254.253 dell@169.254.191.141` (MSI routes 169.254/16 via Tailscale, so `-b` is needed; scp: `-o BindAddress=169.254.254.253`) |
| TRON1 Jetson (user `guest`) | LiDAR, FAST-LIO, our navigation, bridge | from the Dell: `ssh -i ~/.ssh/tron_control_ed25519 guest@10.192.1.3` (key login) |
| TRON1 motion host 10.192.1.2 | LimX controller; WebSocket `ws://10.192.1.2:5000` | used only by the bridge |

- The robot is reachable only when the Dell is on the robot's wifi **TRON1_441-5G** (saved
  NetworkManager connection). On that wifi there is no internet. Normally the Dell is on Savonia-guest.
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
- Remote (LimX quick start): L1+R1 zero calibration (robot lifted), L1+○ prepare, L1+△ walk,
  L1+X squat, both sticks pressed = e-stop. R1+Right = remote-control mode (blue light).
  Avoid R1+Left (developer mode, no controller).
- LiDAR: Livox MID-360, mounted **upside down by design** (LimX applies diag(1,-1,-1)); nothing
  closer than ~0.45 m is reported (blind zone). There is no 180° heading error (checked 2026-12-15).

## 3. Software architecture
```
Livox /livox/lidar ─► FAST-LIO (laserMapping, odometry)
                   └► tron_scan_odom.py ─► /tron/odom, /tron/scan (levelled, obstacles 0.12–1.40 m above floor)
/tron/scan + map  ─► tron_localizer.py ─► TF map→odom, /tron/loc_status (JSON), /tron/pose, /tron/loc_marker
move_base (GlobalPlanner + DWA, max 0.3 m/s) ─► /cmd_vel_nav ─► tron_guard.py ─► /cmd_vel
/cmd_vel ─► bridge/tron_cmd_bridge.py (ros mode) ─► WebSocket request_twist to the motion host
```
- **Localizer**: likelihood-field scan matching on the place's `map.yaml` (outline-only map: occupied
  cells next to free floor; solid furniture blobs made every pose score ~1.0); 2D Pose Estimate
  searches ±0.7 m/±25°; ⌂ Kezdőpont sends the place's `start` with sigma 0.15 m / 7.5° → search
  ±0.3 m/±15° (window from the /initialpose covariance). ④ global search over the whole map:
  refuses when several places look alike (`AMBIGUOUS`) **unless already localized** – then the
  current pose is kept (`KEPT: …`, `decide_global()`). Tracking accepts corrections up to
  `~max_jump` 0.20 m. min_score 0.55, track_score 0.50.
- **Guard** (last safety layer): cuts forward motion when anything is in the front stop box
  (front 0.32 m + 0.25 m + 0.5·v); remembers obstacles that vanish into the blind zone; needs 1 s
  clear before moving again; no turning in place when something is inside the body's swept circle;
  turns in place when the path is >60° off the heading.
- **Bridge**: 30 Hz, 0.3 s watchdog, clamps x ≤ 0.3 m/s, z ≤ 0.5 rad/s, y = 0, lifts small forward
  commands to 0.3 m/s; motion only in WALK, fresh status, localized; per-goal **fence** (radius =
  goal distance + 1.5 m, 3–8 m, re-centred on each new goal; once tripped motion is locked until
  a new goal). Tests: `python3 bridge/test_bridge.py`.
- **Places** (`tron_nav/places/<name>/place.yaml`): map (localization), nav (planning, with
  keepout walls), keepout.yaml, start pose, fence. `lab` = real robot; `campus` = Gazebo map, sim only.

## 4. TRON Control versions and git
- Repo: github.com/Morganaa-01/Tron-Control (public, so the instructor can see it).
- `main` = 1.5.7 era, untouched since. Version branches: `tron-control-1.5.8`, `-1.5.9`,
  `tron-control-1.6.0`, `tron-control-1.6.1`, **`tron-control-1.6.2` (current)**; tags v1.5.6–v1.6.2. `lab-tron1-nav` = lab navigation line,
  `campus-heart` = campus map work; keep them separate.
- Dell installs side by side: `~/.local/share/tron-control-<ver>` with desktop icons. **Use 1.6.2.**
  Source copy used for install: `~/tron_control_162_src` (`bash install.sh`; `TRON_NO_LAUNCH=1` over ssh).
- Robot copies: `~/tron_ws/tron_nav` (ROS_PACKAGE_PATH=~/tron_ws), bridge `~/tron_bridge`. The
  Navigation tab button ① copies tron_nav + bridge from the Dell install to the robot and runs the
  bridge tests.
- Line endings: files written on Windows may be CRLF; convert to LF before using them on Linux.

## 5. Lab procedure (what Morgana does)
1. Dell on wifi TRON1_441-5G. TRON Control 1.6.2. Robot standing anywhere free on the map, nobody within 2 m.
2. Robot tab: ① Kapcsolat (and Óra szinkronizálása after any reboot), ② ROS központ, ③ LiDAR.
3. Navigation tab: Helyszín = Labor; ① (only if code changed), ② Navigáció, ③ RViz,
   2D Pose Estimate in RViz (⌂ Kezdőpont only at the mapping start; ④ only as a check). RViz marker: green "OK 0.xx" =
   localized, red "LOST" = do not send goals. "Mi történik most?" shows every stage live.
4. Robot standing (WALK), remote in hand, ⑤ Mozgás engedélyezése, then 2D Nav Goal in RViz.
   Consecutive goals are allowed. ■ ÁLLJ cancels the goal and stops the bridge.
5. End: ⑥ Navigáció leállítása (also cleans leftovers on the robot), then close the app
   (1.6.1: closing asks once and stops everything the app started; mapping must be saved first).
Mapping (Robot tab): name the map, robot standing still, ④ Térképezés (5 s countdown), drive slowly
with the remote along the walls, return to the start, ⑥ Leállítás és mentés, ⑦ Másolás.
Then `map_from_pcd.py` → `make_nav_map.py` with a keepout polygon → `places/<name>/`.

## 6. Results and logs
- 2026-12-14: first supervised pulses, FAST-LIO maps, tron_nav in sim (`docs/NOTES_2026-12-14_lab.md`).
- 2026-12-15: first autonomous A→B, 4 consecutive goals, turn threshold measured, chair incident
  (below), new lab map `lab_1215` (`docs/NOTES_2026-12-15_lab.md`, `docs/logs_2026-12-15/`).
- Chair incident (13:29): a chair pushed in front entered the LiDAR blind zone, vanished, and the
  old guard released → stop/go bursts into the chair. Fixed in tron_guard (blind-zone memory etc.);
  sim now models the blind zone; sim: 0 collisions in all cases, but sudden obstacles → ABORTED.

## 7. Next steps (in this order)
1. **Live test of 1.6.1** in the lab: ① → ② → ⌂ Kezdőpont → ⑤ → goal (2.9, 0.7), then (5.0, 1.5)
   (reachable corridor along the top wall, see `docs/NOTES_2026-12-15_lab.md`). Check the keepout
   polygon in RViz (first estimate, left edge widened at 16:12).
2. `map_from_pcd.py --outline` option (today the outline map was made by a small script: keep
   occupied cells with a free 8-neighbour). Replay a recording to measure ④ distinctiveness on V3.
3. Detour around sudden obstacles (now safe stop + ABORTED). Sim cases `chair_*`, `box_on_path`.
4. Low obstacles: measure floor noise at 4–6 cm while balancing, then lower `min_h` 0.12 → 0.05–0.06.
5. Live tests (each approved by Morgana): A→B→A, a tall box on the path, a person stepping in
   slowly at ≥1.5 m. Only after 1–2 are done.
6. Optional: OBS on the Dell needs internet + her sudo (`sudo apt install obs-studio`); the built-in
   recorder (Ctrl+Alt+Shift+R, set to unlimited) works now.
7. Campus: `campus` place exists (Gazebo map, sim only); real campus map and tests later.
