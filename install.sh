#!/usr/bin/env bash
set -euo pipefail
source_dir=$(cd -- "$(dirname -- "$0")" && pwd)
# 1.7.1 installs NEXT TO the earlier versions (1.5.6 ... 1.7.0 are not touched).
app_dir="$HOME/.local/share/tron-control-1.7.1"
if ! python3 -c 'import tkinter' 2>/dev/null; then
    printf 'A grafikus ablakhoz python3-tk szükséges. Telepítés:\n'
    printf 'sudo apt install python3-tk\n'
    exit 1
fi
if ! python3 -c 'import numpy' 2>/dev/null; then
    printf 'Figyelem: a 2D térképhez python3-numpy kell: sudo apt install python3-numpy\n'
fi
for binary in ssh scp ssh-copy-id ssh-keygen gnome-terminal; do
    if ! command -v "$binary" >/dev/null; then
        printf 'Hiányzó program: %s\n' "$binary"
        exit 1
    fi
done
mkdir -p "$app_dir" "$HOME/.local/share/applications"
cp "$source_dir/tron_control.py" "$source_dir/local_tools.py" "$source_dir/wf_tron1b_isaaclab.launch" "$source_dir/clock_sync.py" "$source_dir/robot_probe.py" "$source_dir/map_from_pcd.py" "$source_dir/install_clock_rule.sh" "$source_dir/training.world" "$source_dir/live_mapping.rviz" "$source_dir/setup_ssh.sh" "$source_dir/tron.svg" "$source_dir/tron-control-icon.png" "$app_dir/"
chmod +x "$app_dir/tron_control.py" "$app_dir/setup_ssh.sh" "$app_dir/robot_probe.py" "$app_dir/map_from_pcd.py" "$app_dir/install_clock_rule.sh"
cp "$source_dir"/campus_{nav.py,nav.launch,nav.yaml,map.pgm,map.yaml,navigation.rviz} "$source_dir/package.xml" "$source_dir/walker.py" "$app_dir/"
# 1.7.1: Gazebo world made from the real Campus Heart V3 map (world, meshes, its campus_nav map).
rm -rf "$app_dir/sim"
mkdir -p "$app_dir/sim/campus_v3"
cp -r "$source_dir/sim/campus_v3/world" "$app_dir/sim/campus_v3/"
chmod +x "$app_dir/campus_nav.py" "$app_dir/walker.py"
# 1.6.6: animated walking person in Gazebo. Gazebo moves an <actor> only through a plugin,
# so build it here (needs the Gazebo/ROS dev headers of ROS Noetic desktop-full).
# Without it walker.py falls back to the orange cylinder.
rm -f "$app_dir/libtron_walker_actor.so"
if [ -f /opt/ros/noetic/setup.bash ] && command -v g++ >/dev/null; then
    if ( set +u; source /opt/ros/noetic/setup.bash
         g++ -shared -fPIC -O2 "$source_dir/sim/walker_actor_plugin.cc" \
             $(pkg-config --cflags --libs gazebo roscpp std_msgs) \
             -o "$app_dir/libtron_walker_actor.so" ); then
        printf 'Sétáló ember (animált) kész / Animated walking person built.\n'
    else
        printf 'Figyelem: az animált sétáló ember nem fordult le; a narancs henger marad.\n'
        printf 'Warning: animated walking person not built; the orange cylinder is used.\n'
    fi
fi
# 1.5.8+: navigation tab (A→B on the real robot or in the 2D simulator) + place packages
cp "$source_dir/nav_panel.py" "$source_dir/BEMUTATO_HU.txt" "$app_dir/"
rm -rf "$app_dir/tron_nav" "$app_dir/bridge"
cp -r "$source_dir/tron_nav" "$source_dir/bridge" "$app_dir/"
find "$app_dir/tron_nav" "$app_dir/bridge" -name __pycache__ -prune -exec rm -rf {} +
chmod +x "$app_dir"/tron_nav/scripts/*.py "$app_dir"/tron_nav/tools/*.sh "$app_dir"/tron_nav/tools/*.py
python3 - "$app_dir" <<'PY'
import os,shlex,subprocess,sys
from pathlib import Path
p=Path(sys.argv[1]); home=Path.home()
# Desktop Exec follows freedesktop quoting, not shell syntax.
def dq(s): return '"'+str(s).replace('\\','\\\\').replace('"','\\"').replace('`','\\`').replace('$','\\$')+'"'
text='[Desktop Entry]\nVersion=1.0\nType=Application\nName=TRON Control 1.7.1\nComment=LiDAR, térképezés, navigáció / mapping, navigation\nExec=python3 '+dq(p/'tron_control.py')+'\nIcon='+str(p/'tron-control-icon.png')+'\nStartupWMClass=TronControl171\nTerminal=false\nCategories=Science;Education;\n'
launcher=home/'.local/share/applications/tron-control-1.7.1.desktop'
launcher.write_text(text); launcher.chmod(0o755)
try: desktop=Path(subprocess.check_output(['xdg-user-dir','DESKTOP'],text=True).strip())
except (OSError,subprocess.CalledProcessError): desktop=home/'Desktop'
if desktop!=home:
    desktop.mkdir(parents=True,exist_ok=True)
    target=desktop/'TRON-Control-1.7.1.desktop'; target.write_text(text); target.chmod(0o755)
    subprocess.run(['gio','set',str(target),'metadata::trusted','true'],check=False,stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
print('Telepítés kész / Installed: TRON Control 1.7.1 (az 1.5.6–1.7.0 megmaradt / 1.5.6–1.7.0 kept).')
print('Ha az asztali ikon szövegszerkesztőt nyit: jobb klikk → Allow Launching / Indítás engedélyezése.')
PY
# TRON_NO_LAUNCH=1: install only (e.g. over ssh), do not open the window
if [ -z "${TRON_NO_LAUNCH:-}" ]; then
    python3 "$app_dir/tron_control.py"
fi
