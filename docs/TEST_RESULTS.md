# TRON Control – test results (state 2026-12-19, version 1.7.1)

## 1. Unit tests (`python3 -m pytest`, repo root, ROS Noetic docker / Dell)
- 1.7.1 (2026-12-19): **213 passed, 1 skipped** (test_158 … test_171 + bridge); new: Campus Heart V3
  Gazebo world (map = world boxes, generator, launch with V3 start and map).
- 1.7.0: **208 passed, 1 skipped** (test_158 … test_170 + bridge). `test_171.py` also checks docstrings on
  every def/class, the version number everywhere and the key safety limits.

## 2. Safety bridge tests (`bridge/test_bridge.py`)
- **RESULT ALL PASSED** (speed limits 0.4 m/s lockout, watchdog, fence incl. per-place 40 m ceiling,
  foreign motion / drift lock, pulse length limit). Also run by Navigation ① on every update.

## 3. Simulation (`tron_nav/tools/run_sim_tests.sh`, 2D sim + move_base + guard + bridge logic)
### Campus Heart V3 (`PLACE=campus_v3`), version 1.7.0 – **10/10**
| Case | Result | Time |
|---|---|---|
| c_lane_east_9m | SUCCEEDED | 32 s |
| c_far_east_24m | SUCCEEDED | 80 s |
| c_around_platform | SUCCEEDED | 43 s |
| c_west_corridor | SUCCEEDED | 26 s |
| c_turn_back | SUCCEEDED | 32 s |
| c_chair_beside | SUCCEEDED | 33 s |
| c_person_steps_in | SUCCEEDED | 36 s |
| c_goal_in_keepout | rejected (correct) | 10 s |
| c_blocked_detour (wall across the lane, 24 m goal) | SUCCEEDED, 36 m detour | 125 s |
| c_person_leaves (person 0.5 m ahead, walks off) | SUCCEEDED, restart 2.9 s | 38 s |

Raw: `docs/sim_results_2026-12-18_tc170_campus_v3.jsonl` (also tc169, tc168). Dell re-run of
`c_blocked_detour` (1.6.9) and `c_person_leaves` (1.7.0): PASSED.

### Lab (`PLACE=lab`), version 1.6.9 – 12/13
`slalom_tight` fails since 1.6.3 (known, 7 cm vs 8 cm clearance). Raw: `docs/sim_results_2026-12-18_tc169_lab.jsonl`.
Lab not re-run for 1.7.0 (Morgana, 2026-12-18: Campus Heart only from now on).

## 4. Real robot
| Date | Place | Version | Result |
|---|---|---|---|
| 2026-12-15 | lab | 1.5.9–1.6.2 | first documented A→B (~3 m), 4/4 goals in a row, longest ~7 m, 0 collisions |
| 2026-12-16 | lab | 1.6.3–1.6.4 | 20 goals reached, first real back-out |
| 2026-12-18 | Campus Heart | 1.6.9 | 15.8, 16.5, 12.3, 24.7, 2.8 m reached; long stops traced to blind memory + guard crash |
| 2026-12-18 | Campus Heart | **1.7.0** | **18/18 goals reached** (0.9–22.8 m), 0 collisions, no guard crash, no drift |

1.7.0 goals in order (18:24–19:10): 15.8, 20.3, 22.8, 6.0, 3.5, 0.9, 2.8, 11.3, 15.7, 14.8, 13.7,
15.4, 15.0, 16.0, 14.8, 13.0, 8.1, 6.9 m. Five stalls (0.5–2.5 min) in the lane y ≈ 0–1.5,
x ≈ 3–10 (objects not in the map) – see `docs/NOTES_2026-12-18_campus.md`.
