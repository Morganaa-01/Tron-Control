# 2026-12-18 – Campus Heart: mapping + first autonomous runs (real robot)

Times are Dell / Helsinki time (UTC+2). Data (bags + logs, not in git) is on the MSI:
`C:\Users\MSI\Pictures\Tron\data_campus\` (`run_1218_169`, `run_1218_170`), copies on the Dell.

## Mapping
- 13:40–13:44 `Campus_heartV3` (550 MB PCD, clean) → place `campus_v3` (1.6.7): people trails erased,
  outline localization map, keepout/virtual walls first estimate, ~300 m² reachable.
- `campus_heartV2` (Odometry dropout) kept on the robot only; the first test map was deleted (approved).

## Versions used today
| Version | What | Real-robot result |
|---|---|---|
| 1.6.8 | goal-approach creep, no false stop-all error | goals 13–15 m stopped by the 8 m per-goal fence |
| 1.6.9 | per-place fence (campus_v3: goal + 8 m, max 40 m), detour sim | 16:54–17:02: 15.8 m, 16.5 m, 12.3 m OK; stalls (see below) |
| 1.7.0 | forget people who walk off (`seen_free`), blind memory 5 s, guard cannot die | 18:24–19:10: **18 goals reached** (0.9–22.8 m), first real back-out |

## Findings
1. **Blind-zone memory kept people for 30 s** (1.6.9 bag): scan_obs empty within 1.4–2 m, but
   scan_nav had 100+ remembered points at 0.45–0.50 m ("too close to turn"), ~85 s standing in total.
   Fixed in 1.7.0 (visible-but-free points dropped at once, blind keep 5 s – Morgana's choice).
2. **tron_guard crashed 3× in 1.6.9** (`self.plan` replaced by the plan callback while read →
   numpy shape error; a rospy.Timer exception ends the timer). Robot stood still (bridge watchdog)
   for 1–2 min. Fixed in 1.7.0 (local copy + `safe_tick`). No crash in 1.7.0 (30+ min).
3. **Zero drift** (robot rolls 0.4–1.0 m/s with zero command) at 17:02, 17:09, 17:19: bridge
   FOREIGN MOTION / DRIFT lock worked every time. Fix = sit, zero calibration L1+R1 (robot lifted –
   needs a second person), stand. Not seen after the 18:10 battery swap.
4. **1.7.0: 5 stalls in the same lane in front of the platform** (y ≈ 0–1.5, x ≈ 3–10; at 18:36,
   18:53, 19:01, 19:06, 19:09; 30 s – 2.5 min each). The map is free there, but the live scans
   (both `/tron/scan_obs` and the higher `/tron/scan`) see obstacles at 0.45 m on one side and
   0.8–0.9 m on the other in 46–58 % of the frames taken in cells (8,1), (9,1), (3,1), (9,0)
   → real tall objects there that are not in the map (to confirm what: chairs / people / stand).
   DWA then reports "failed to produce path", the guard turns in place again and again, back-out
   finds "nothing free behind".
5. Navigation tab always opens with place `lab` (navigation was started once with the lab map).
6. Battery is only logged when the bridge starts (no live value).

## Next (1.7.1 plan)
- If DWA finds no path for 15–20 s: back out once, then abort the goal with a clear HU/EN message
  (no endless turning).
- Default place `campus_v3`, remember the last place and mode.
- Check what stands in the lane (Morgana) → virtual wall / keepout or map update.
- Live battery value in the GUI.
