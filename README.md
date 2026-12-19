# TRON Control

Python/Tkinter desktop application for the Savonia TRON1 robotics project.
Version **1.7.1 — 2026-12-19** (autonomous A→B navigation, bilingual UI, fully documented code; real Campus Heart map; Gazebo: Campus Heart V3 world from the real map, green virtual walls, animated walking person). English by default; Hungarian is also available. Existing language preferences are preserved.

Simulation pictures (Gazebo, Campus Heart V3 world and the older world): [docs/SIMULATION_IMAGES.md](docs/SIMULATION_IMAGES.md)


## Features

- SSH setup, ROS master and Livox MID-360 startup
- FAST-LIO mapping, single-PCD saving and SHA-256 verified copy
- Live RViz view and raw ROS bag recording
- Robot clock correction and live status monitoring
- Save-first process shutdown and dedicated LiDAR stop
- Local Gazebo launch selection and world-only environments
- Experimental read-only LiDAR proximity display
- Robot clock check before LiDAR start (optional `install_clock_rule.sh`)
- Survey button (`robot_probe.py`) and PCD → 2D occupancy map converter (`map_from_pcd.py`)
- 5 s stand-still countdown before FAST-LIO
- Campus navigation helpers (`campus_nav.*`, `make_campus_map.py`)

## Installation

Target: Ubuntu 20.04, ROS Noetic, Python 3.8+, tkinter, OpenSSH tools,
gnome-terminal. Install RViz, Gazebo, PCL viewer and the LimX simulation
workspace separately as needed. 1.7.1 installs side by side with older versions
(`~/.local/share/tron-control-1.7.1`). Robot workspace paths are project-specific;
review ROOT and SETUP in tron_control.py before use with another setup.

```bash
git clone https://github.com/Morganaa-01/Tron-Control.git
cd Tron-Control
bash install.sh
```

The installer creates a desktop launcher and installs local app files.

## Documentation

- [Code guide: architecture, safety layers, file map](docs/CODE_GUIDE.md)
- [Handoff: state, procedures, open problems](docs/HANDOFF.md)

- [Magyar útmutató](README_HU.txt)
- [English guide](README_EN.txt)

## Tests

```bash
python3 -m unittest discover -s . -p 'test*.py'
```

Automated tests do not replace hardware and GUI integration checks.
Proximity monitoring does not stop robot motion. Process shutdown is not a
robot emergency stop. Autonomous navigation is not implemented.
Credentials, SSH keys, recordings and private settings are not included.

## Versions

Tagged releases: `v1.5.6`, `v1.5.7`. See the git history for changes.
