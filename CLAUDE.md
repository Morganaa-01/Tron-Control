# CLAUDE.md – TRON1 autonomous navigation (TRON Control)

Start here, then read **docs/HANDOFF.md** (full state, versions, procedures, open problems) and the
newest `docs/NOTES_*_lab.md` / `docs/NOTES_2026-12-18_campus.md`. Current version: **TRON Control 1.7.1** (branch `tron-control-1.7.1`).
Code map: **docs/CODE_GUIDE.md**. Test results: **docs/TEST_RESULTS.md**.

## Who / how to talk
- The user (Morgana) is a university student. She writes **Hungarian**: answer in Hungarian,
  short, plain sentences, numbered steps when she has to press buttons.
- She is in the lab with the robot only on lab days; otherwise work in simulation.

## Goal
LimX **TRON1** (wheel-legged, upside-down Livox MID-360) drives **fully autonomously from A to B**:
first in the robotics lab (place `lab`), later on campus (place `campus`). The professor must be
able to run the demo **without Claude**, using the TRON Control GUI on the Dell laptop and
`BEMUTATO_HU.txt`.

## Hard rules (safety and repo)
- **The robot moves only with Morgana present and after she approves each motion step in chat.**
  Read-only checks (listen, status, logs) are fine without asking.
- Never store or print passwords (robot sudo, Dell), wifi keys or tokens. She types passwords in
  the terminal herself. Never put secrets in the repo.
- Do not run `install_clock_rule.sh` (sudoers change) without explicit approval.
- Don't upgrade the Dell OS (Ubuntu 20.04, ROS Noetic). Free tools only.
- Don't modify installed TRON Control versions on the Dell; install new versions side by side
  (`~/.local/share/tron-control-X.Y.Z`, `install.sh`). Don't touch LimX original files on the robot.
- Git: **never rewrite or force-push `main`**; work on version branches (`tron-control-X.Y.Z`).
  Keep `lab-tron1-nav` (lab) and `campus-heart` (campus) separate. No large bag/pcd files.
- New behaviour is tested in the Dell simulation first (`tron_nav/tools/run_sim_tests.sh`), and
  bridge tests (`bridge/test_bridge.py`) must pass, before it goes to the robot.
- Stop only processes you started.

## Layout
- `tron_control.py` (GUI, tabs Robot • mapping / Navigation / Gazebo), `nav_panel.py` (Navigation tab).
- `bridge/tron_cmd_bridge.py`: the only thing that sends motion (WebSocket to the motion host).
- `tron_nav/`: ROS package (localizer, levelled scan, move_base config, guard, sim, places/).
- `map_from_pcd.py`: FAST-LIO PCD → 2D map. `tron_nav/tools/make_nav_map.py`: map → planning map.
- Tests: `test_*.py` (GUI/logic), `bridge/test_bridge.py`, `tron_nav/tools/run_sim_tests.sh` (Dell;
  `CASES="a b"` runs only some cases, `PLACE=lab` default).
- No floor tape or lab-only tricks: everything must also work on campus (Morgana, 2026-12-15).
- UI texts: Hungarian AND English (TEXTS_EN in nav_panel.py, TRANSLATIONS in tron_control.py) for every new text (Morgana, 2026-12-16).
- Code comments/docstrings in English; every def/class has a docstring (`test_171.py` checks it).
- The robot keeps a gap (≥ ~0.10 m real body ↔ obstacle); prefer stopping over squeezing past.
