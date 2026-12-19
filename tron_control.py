"""TRON Control — the operator GUI on the Dell laptop (Ubuntu 20.04 / Python 3.8+, standard library only).

Tabs:
  Robot • mapping      ① connection ② ROS master ③ LiDAR ④ FAST-LIO mapping ⑤ RViz ⑥ stop + save ⑦ copy map
  Navigation • A→B     nav_panel.NavPanel (autonomous A→B on the real robot or in a 2D simulator)
  Data • checks        open a PCD, preflight check, raw rosbag recording, 2D map from a PCD
  Simulation • Gazebo  local Gazebo worlds (Campus Heart, WF_TRON1B, walking person)
  Live proximity       nearest LiDAR point, shown as information only (never a permission to move)

How it works:
  * Everything on the robot is done over ssh (key ~/.ssh/tron_control_ed25519, user guest).
    Small Python helper scripts (the *_CHUNKS / VALIDATE* strings below) are sent base64-encoded
    with pycmd(), so file and map names never become shell code.
  * Slow work runs in one worker thread at a time (App.task). Worker threads never touch Tk
    widgets: they put events on a queue (App.emit) and App.pump() applies them in the Tk loop.
  * Every button shows its state with a symbol and colour: … running, ● OK, ! error, ○ stopped.
  * Logs: ~/.local/state/tron-control/ (session_*.log, one file per process, navigation_*.log).
  * This program never sends motion commands; only the bridge (Navigation tab ⑤) can move the robot.

File layout:
  1. version and timing constants
  2. remote helper scripts (run on the robot through pycmd)
  3. translations (Hungarian -> English)
  4. small pure helpers (clock, survey text, window layout) — unit-tested
  5. App: building the window, event pump, ssh helpers, then one method per button
"""

import base64
import hashlib
import ipaddress
import json
import os
from pathlib import Path
import queue
import re
import shlex
import subprocess
import tempfile
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox, filedialog

# ---------------------------------------------------------------------------------------------------
# 1. Version and timing
# ---------------------------------------------------------------------------------------------------
APP_VERSION = '1.7.1'
RELEASE_DATE = '2026-12-17'
CLOCK_LIMIT = 5.0  # seconds; FAST-LIO and the raw recorder refuse larger offsets
STILL_SECONDS = 5  # robot stands still at the start point before FAST-LIO starts
STILL_AFTER = 3  # ...and a little longer while FAST-LIO initializes


def status_color(text):
    """Text colour for a status string, chosen by its first symbol (! red, ● green, … amber)."""
    if text.startswith('!'):
        return '#c62828'
    if text.startswith('●'):
        return '#16803c'
    if text.startswith('…'):
        return '#946200'
    return '#666666'


def version_banner():
    """Version line shown in the window title and at the top of the window."""
    return 'TRON Control ' + APP_VERSION + ' • ' + RELEASE_DATE


# ---------------------------------------------------------------------------------------------------
# 2. Robot paths and remote helper scripts (sent with pycmd, run by python3 on the robot)
# ---------------------------------------------------------------------------------------------------
# FAST-LIO package on the robot (PCD files are saved in ROOT/PCD) and its workspace setup file.
ROOT = '/home/guest/catkin_ws/src/fast-lio-mapping_and_localization-sc-qn/third_party/FAST_LIO'
SETUP = '/home/guest/catkin_ws/devel_isolated/setup.bash'
# GUI settings on the Dell (IP, folders, language, ...).
CONFIG = Path.home() / '.config/tron-control/settings.json'
# VALIDATE: check that a binary PCD file is complete (header + exact byte size). Prints JSON.
VALIDATE = "\nimport os, json, sys\np=sys.argv[1]\nwith open(p,'rb') as f:\n    h={}\n    for i in range(64):\n        line=f.readline(4096)\n        if not line or len(line)>=4096: raise RuntimeError('Hibas PCD fejlec')\n        s=line.decode('ascii').strip()\n        if not s or s.startswith('#'): continue\n        key, *values=s.split(); h[key]=values\n        if key=='DATA': break\n    else: raise RuntimeError('Nincs DATA sor')\n    offset=f.tell()\nif h.get('DATA')!=['binary']: raise RuntimeError('Csak binary PCD ellenorizheto')\nn=int(h['POINTS'][0]); sizes=list(map(int,h['SIZE']))\ncounts=list(map(int,h.get('COUNT',['1']*len(sizes))))\nif len(sizes)!=len(counts): raise RuntimeError('Hibas mezok')\nexpected=offset+n*sum(a*b for a,b in zip(sizes,counts))\nif n<=0 or os.path.getsize(p)!=expected: raise RuntimeError('Hianyos PCD fajl / hibas meret')\nprint(json.dumps({'bytes':expected,'points':n,'path':p}))\n"


# Remote scripts are encoded by pycmd; user names never become shell code.

# LIVE_HEALTH: listen 2.5 s; count LiDAR / IMU / mapped cloud messages, find the nearest LiDAR point
# (ignoring the first 0.5 m), and list the running nodes. Used by the 5 s health monitor.
# Measures arrival of new messages, not potentially unsynchronized header stamps.
LIVE_HEALTH = r"""
import json,time,math,threading
import rospy,rosgraph
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu,PointCloud2
rospy.init_node('tron_health_probe',anonymous=True,disable_signals=True)
counts={'lidar':0,'imu':0,'cloud':0}; nearest=[None]; lock=threading.Lock()
def lidar(m):
    ranges=[math.sqrt(p.x*p.x+p.y*p.y+p.z*p.z) for p in m.points if all(math.isfinite(v) for v in (p.x,p.y,p.z)) and p.x*p.x+p.y*p.y+p.z*p.z>=0.25]
    with lock:
        counts['lidar']+=1
        if ranges: nearest[0]=min(ranges) if nearest[0] is None else min(nearest[0],min(ranges))
def count(k):
    def callback(m):
        with lock: counts[k]+=1
    return callback
subs=[rospy.Subscriber('/livox/lidar',CustomMsg,lidar,queue_size=1),rospy.Subscriber('/livox/imu',Imu,count('imu'),queue_size=10),rospy.Subscriber('/cloud_registered',PointCloud2,count('cloud'),queue_size=1)]
time.sleep(2.5)
state=rosgraph.Master('/tron_health_probe').getSystemState()
nodes=sorted(set(n for group in state for topic, names in group for n in names))
with lock: print(json.dumps({'counts':counts,'nearest':nearest[0],'nodes':nodes}))
"""

# PREFLIGHT: robot clock (epoch), free disk under ROOT and available memory. Prints JSON.
PREFLIGHT = r"""
import os,sys,time,json,shutil
memory={}
with open('/proc/meminfo') as f:
    for line in f:
        k,v=line.split(':',1); memory[k]=int(v.split()[0])*1024
usage=shutil.disk_usage(sys.argv[1])
print(json.dumps({'epoch':time.time(),'disk_free_GiB':round(usage.free/2**30,2),'memory_available_GiB':round(memory['MemAvailable']/2**30,2)}))
"""
# VALIDATE_BAGS: a raw recording folder has closed, non-empty bags with LiDAR and IMU; write manifest.json.
VALIDATE_BAGS = r"""
import os,sys,glob,json,rosbag
folder=sys.argv[1]
if glob.glob(folder+'/*.active'): raise RuntimeError('Recording still active or interrupted: preserve .active files')
files=sorted(glob.glob(folder+'/*.bag'))
if not files: raise RuntimeError('No closed bag files')
entries=[];counts={}
for p in files:
    with rosbag.Bag(p,'r') as b:
        topics=b.get_type_and_topic_info().topics
        for topic,info in topics.items(): counts[topic]=counts.get(topic,0)+info.message_count
        if not topics: raise RuntimeError('Empty bag: '+p)
    entries.append({'path':p,'bytes':os.path.getsize(p)})
if any(counts.get(t,0)==0 for t in ['/livox/lidar','/livox/imu']): raise RuntimeError('Missing LiDAR or IMU messages')
result={'format':'tron-bag-1','files':entries,'topic_messages':counts}
with open(folder+'/manifest.json.tmp','w') as f: json.dump(result,f,indent=2)
os.replace(folder+'/manifest.json.tmp',folder+'/manifest.json')
print(json.dumps(result))
"""

# PREPARE_CHUNKS: before mapping, archive a leftover scans*.pcd, create the new recording folder,
# and write its recording.launch (FAST-LIO mapping launch with PCD saving switched on).
PREPARE_CHUNKS = r"""
import os,sys,glob,json
from xml.sax.saxutils import escape
root,dest=sys.argv[1:3]
import time
left=glob.glob(root+'/PCD/scans*.pcd')
if left:
    # A leftover from an earlier FAST-LIO run: keep it, but move it out of the way (never delete).
    keep=root+'/PCD/archived_scans_'+time.strftime('%Y%m%d_%H%M',time.localtime(max(os.path.getmtime(p) for p in left)))
    while os.path.lexists(keep): keep+='_'
    os.mkdir(keep)
    for p in left: os.rename(p,keep+'/'+os.path.basename(p))
    sys.stderr.write('archived leftover '+' '.join(os.path.basename(p) for p in left)+' -> '+keep+'\n')
if os.path.lexists(dest): raise RuntimeError('Recording folder already exists')
os.mkdir(dest)
launch=dest+'/recording.launch'
xml='<launch><include file="'+escape(root+'/launch/mapping_mid360.launch')+'"><arg name="rviz" value="false"/></include><param name="/pcd_save/pcd_save_en" type="bool" value="true"/><param name="/pcd_save/interval" type="int" value="-1"/></launch>'
with open(launch,'x') as f: f.write(xml)
print(launch)
"""

# FINALIZE_CHUNKS: after mapping, check that the numbered PCD parts are complete and without gaps,
# validate each, hard-link them into the recording folder (never copy / delete data first),
# and write manifest.json.
FINALIZE_CHUNKS = r"""
import os,sys,glob,json,subprocess
root,dest,validator=sys.argv[1:4]
files=glob.glob(root+'/PCD/scans_*.pcd')
files.sort(key=lambda p:int(os.path.basename(p)[6:-4]))
indices=[int(os.path.basename(p)[6:-4]) for p in files]+[int(os.path.basename(p)[6:-4]) for p in glob.glob(dest+'/scans_*.pcd')]
if indices and sorted(set(indices))!=list(range(1,max(indices)+1)): raise RuntimeError('Missing numbered PCD part; preserve recording')
if os.path.exists(root+'/PCD/scans.pcd'): files.append(root+'/PCD/scans.pcd')
# Include files already archived by an interrupted finalize operation.
archived=glob.glob(dest+'/scans*.pcd')
if not files and not archived: raise RuntimeError('No saved PCD files found')
for p in files+archived:
    subprocess.check_output([sys.executable,'-c',validator,p])
for p in files:
    target=dest+'/'+os.path.basename(p)
    if os.path.exists(target):
        if not os.path.samefile(p,target): raise RuntimeError('Archive collision')
    else: os.link(p,target)
    os.unlink(p)
entries=[]
for p in sorted(glob.glob(dest+'/scans*.pcd')):
    entries.append(json.loads(subprocess.check_output([sys.executable,'-c',validator,p])))
# Read the mode saved with this run; older recordings remain supported.
interval=100
launch=dest+'/recording.launch'
if os.path.isfile(launch):
    import xml.etree.ElementTree as ET
    for param in ET.parse(launch).getroot().findall('param'):
        if param.get('name')=='/pcd_save/interval': interval=int(param.get('value'))
manifest={'format':'tron-recording-1','interval_frames':interval,'files':entries}
with open(dest+'/manifest.json.tmp','w') as f: json.dump(manifest,f,indent=2)
os.replace(dest+'/manifest.json.tmp',dest+'/manifest.json')
print(json.dumps(manifest))
"""

# LIST_RECORDING: validate and list the PCD files of a recording folder (or one legacy .pcd file).
LIST_RECORDING = r"""
import os,sys,json,subprocess
p,validator=sys.argv[1:3]
if os.path.isdir(p):
    with open(p+'/manifest.json') as f: m=json.load(f)
    names=[os.path.basename(x['path']) for x in m['files']]
    if not names or len(names)!=len(set(names)): raise RuntimeError('Invalid manifest')
    if any(not __import__('re').fullmatch(r'scans(?:_[0-9]+)?\.pcd',n) for n in names): raise RuntimeError('Invalid PCD name')
    paths=[p+'/'+n for n in names]
else: paths=[p]
print(json.dumps([json.loads(subprocess.check_output([sys.executable,'-c',validator,x])) for x in paths]))
"""


def pycmd(script, *args):
    """Shell command that runs `script` with python3 on the robot, with *args as sys.argv[1:].

    The script travels base64-encoded and every argument is shell-quoted, so nothing typed in
    the GUI (map names, paths) can be interpreted as shell code.
    """
    encoded = base64.b64encode(script.encode()).decode()
    code = 'import base64;exec(base64.b64decode(%r))' % encoded
    return 'python3 -c ' + shlex.quote(code) + ''.join((' ' + shlex.quote(str(a)) for a in args))


def environment(ip):
    """Shell prefix for ROS commands on the robot: source the catkin workspace, point at its master."""
    return (
        'source '
        + shlex.quote(SETUP)
        + ' && export ROS_MASTER_URI='
        + shlex.quote('http://' + ip + ':11311')
        + ' ROS_IP='
        + shlex.quote(ip)
        + ' && unset ROS_HOSTNAME && '
    )


# ---------------------------------------------------------------------------------------------------
# 3. Translations (Hungarian -> English)
# ---------------------------------------------------------------------------------------------------
# The UI is written in Hungarian. TRANSLATIONS gives the English text of every UI string;
# REVERSE goes back (needed when the language is switched while texts are already on screen).
# Every Hungarian text maps to a different English text, so REVERSE is exact.
# Project rule (since 1.6.4): every new UI text gets its English version here
# (Navigation tab texts: nav_panel.TEXTS_EN).
LANGUAGE = 'hu'
TRANSLATIONS = {
    # Robot • mapping tab: buttons, hints, dialogs and log messages (1.5.6)
    'TRON Control • Jenna': 'TRON Control • Jenna',
    'Kapcsolódás → LiDAR → térképezés → mentés → másolás': 'Connect → LiDAR → mapping → save → copy',
    '⚿  SSH beállítása': '⚿  Set up SSH',
    '↻  Állapot frissítése': '↻  Refresh status',
    '▤  Térképmappa': '▤  Map folder',
    'Robot IP:': 'Robot IP:',
    '①  Kapcsolat ellenőrzése': '①  Check connection',
    'SSH és robotóra ellenőrzése.': 'Check SSH and the robot clock.',
    '②  ROS központ indítása': '②  Start ROS master',
    'A LiDAR külön ROS központja: 10.192.1.3:11311.': 'Separate LiDAR ROS master on the selected robot IP.',
    '③  LiDAR indítása': '③  Start LiDAR',
    'Livox MID-360 • pontfelhő és IMU.': 'Livox MID-360 • point cloud and IMU.',
    '④  Térképezés indítása': '④  Start mapping',
    '⑤  Élő térkép megnyitása': '⑤  Open live map',
    'RViz a Dell gépen; a mentett beállítás kiválasztható.': 'RViz on the Dell; choose a saved configuration.',
    '⑥  Leállítás és mentés': '⑥  Stop and save',
    'Csak az itt indított FAST-LIO-t állítja le szabályosan.': 'Gracefully stops only FAST-LIO started here.',
    '⑦  Mentett térkép másolása': '⑦  Copy saved map',
    'Ellenőrzött másolat a Dellre, SHA-256 összehasonlítással.': 'Copy to the Dell with SHA-256 verification.',
    '— nincs ellenőrizve': '— not checked',
    'Új térkép neve:': 'New map name:',
    'Másolás célja:': 'Copy destination:',
    'Tallózás…': 'Browse…',
    'RViz-beállítás…': 'RViz configuration…',
    'Napló • a zöld állapotot a ROS ellenőrzése igazolja, nem pusztán a gombnyomás.': 'Log • ROS checks confirm the running status; clicking a button alone does not.',
    'Első használat: SSH beállítása, majd Kapcsolat ellenőrzése. A jelszót nem tároljuk.\nA már meglévő Jenna_test_map.pcd másolásához a 7. gombot válaszd.\n': 'First use: Set up SSH, then Check connection. Your password is not stored.\nTo copy the existing Jenna_test_map.pcd, use button 7.\n',
    'HIBA: ': 'ERROR: ',
    'Folyamatban': 'In progress',
    'Várd meg az aktuális művelet végét.': 'Wait for the current operation to finish.',
    'IP-cím': 'IP address',
    'Érvényes IPv4-címet adj meg.': 'Enter a valid IPv4 address.',
    'SSH-parancs sikertelen': 'SSH command failed',
    '… ellenőrzés': '… checking',
    'A ROS workspace nem található.': 'ROS workspace was not found.',
    'Robot elérhető. Robotóra: ': 'Robot reachable. Robot clock: ',
    '● SSH elérhető': '● SSH reachable',
    '● ROS központ elérhető': '● ROS master reachable',
    '○ nem elérhető': '○ unreachable',
    '● node válaszol': '● node responding',
    '○ nem fut': '○ not running',
    ': üzenet érkezik.\n': ': messages received.\n',
    ': 5 másodperc alatt nincs üzenet.\n': ': no messages within 5 seconds.\n',
    'Térképnév': 'Map name',
    'Angol betűk, számok, kötőjel és aláhúzás; legfeljebb 80 karakter.': 'Use English letters, digits, hyphens or underscores; up to 80 characters.',
    '● már fut': '● already running',
    '● már fut (külső)': '● running externally',
    'Előbb indítsd el a LiDAR-t.': 'Start LiDAR first.',
    '… indul': '… starting',
    'A folyamat kilépett; részletek a naplóban.': 'The process exited; see the log for details.',
    '● működik (itt indult)': '● running (started here)',
    'Az indulás még nincs igazolva. Használd az Állapot frissítése gombot.': 'Startup has not been confirmed yet. Click Refresh status.',
    '○ leállt (%s)': '○ stopped (%s)',
    'Térképezés': 'Mapping',
    'Csak az ebből az ablakból indított térképezést tudom leállítani. A korábbi mentés másolásához használd a 7. gombot.': 'Only mapping started from this window can be stopped here. Use button 7 to copy an existing map.',
    '… leállítás / írás': '… stopping / writing',
    'A leállítás még tart. Nem küldtem kényszerleállítást. Nézd meg a naplót; ne zárd be az ablakot.': 'Shutdown is still in progress. No forced stop was sent. Check the log and keep this window open.',
    'Az SSH/roslaunch hibával lépett ki; a scans.pcd-t külön ellenőrizni kell.': 'SSH/roslaunch exited with an error; scans.pcd needs a separate check.',
    '● méret ellenőrizve': '● file size verified',
    'Mentve saját néven: ': 'Saved with a unique name: ',
    '\nPCD-ellenőrzés: ': '\nPCD verification: ',
    'Meglévő térkép': 'Existing map',
    'Név': 'Name',
    'Csak angol betű, szám, kötőjel és aláhúzás.': 'Use only English letters, digits, hyphens and underscores.',
    'Már létezik a célfájl: ': 'Destination already exists: ',
    '… másolás; várj': '… copying; please wait',
    'Másolás indul: %.2f GB. Maradj a robot Wi-Fi-jén.\n': 'Copying %.2f GB. Stay connected to the robot Wi-Fi.\n',
    'Másolási hiba': 'Copy failed',
    'Eltérő fájlméret': 'File size mismatch',
    '… SHA-256 ellenőrzés': '… checking SHA-256',
    'Eltérő SHA-256 ellenőrzőösszeg': 'SHA-256 checksum mismatch',
    '● másolat ellenőrizve': '● copy verified',
    'Kész, azonos SHA-256: ': 'Done, matching SHA-256: ',
    'RViz beállítás': 'RViz configuration',
    '↗ megnyitás kérve': '↗ launch requested',
    'Még futnak folyamatok': 'Processes are still running',
    'Az ablakot nyitva tartom. Előbb mentsd a térképet. A ROS/LiDAR folyamatok leállításához használd a lenti lehetőséget.': 'This window will stay open. Save the map first. Use the next option to stop ROS/LiDAR processes.',
    'Munkamenet vége': 'End session',
    'Leállítsam az itt indított LiDAR-t és ROS központot? A külső folyamatokhoz nem nyúlok.': 'Stop LiDAR and ROS master started here? External processes will be left running.',
    'Az itt indított folyamatok leálltak. Most bezárhatod az ablakot.\n': 'Processes started here have stopped. You can close this window now.\n',
    'Nyelv / Language:': 'Nyelv / Language:',
    # Robot terminal and log windows
    '▣  Robot terminál': '▣  Robot terminal',
    '▣ Napló': '▣ Log',
    'Jelszó: az SSH beállítása gomb termináljában. Gépeléskor nem látszanak karakterek.': 'Password: enter it in the Set up SSH terminal. Typed characters are not displayed.',
    'A ROS, LiDAR és FAST-LIO egyszerre fut. A külön naplóterminálok bezárása nem állítja le őket.': 'ROS, LiDAR and FAST-LIO run concurrently. Closing their log terminals does not stop them.',
    'Ehhez a folyamathoz még nincs saját napló. Ha külső terminálban fut, ott követhető.': 'No managed log yet. If started externally, follow it in its original terminal.',
    'Naplóterminál nem nyitható meg: ': 'Could not open log terminal: ',
    'NAPLÓABLAK — csak megfigyelés. A leállítást és mentést a vezérlőablakban végezd.\n': 'LOG WINDOW — viewing only. Stop and save from the control window.\n',
    'Robot terminál: a kézi parancsok nem kerülnek az alkalmazás folyamatkezelésébe.\n': 'Robot terminal: manual commands are not managed by the application.\n',
    'Folyamat kilépési kódja: ': 'Process exit code: ',
    # Wording corrected in later versions
    'Mentés: egy PCD a leállításkor; addig RAM-ban gyűlik. Először rövid próba.': 'Saving: one PCD when mapping stops; points accumulate in RAM. Start with a short test.',
    'FAST-LIO • minden felvétel külön mappába kerül.': 'FAST-LIO • each recording gets a separate folder.',
    'Roboton lévő felvételmappa vagy régi fájl neve (.pcd nélkül):': 'Recording folder or legacy file name on robot (without .pcd):',
    'Előbb fejezd be az előző felvétel mentését.': 'Finish saving the previous recording first.',
    # Tabs, Data • checks tab, raw recording, Simulation • Gazebo tab
    'Robot • térképezés': 'Robot • mapping',
    'Adatok • ellenőrzés': 'Data • checks',
    'Szimuláció • Gazebo': 'Simulation • Gazebo',
    'Adatok és indulási ellenőrzés': 'Data and preflight checks',
    '▣ Mentett pontfelhő megnyitása': '▣ Open saved point cloud',
    '✓ Indulási ellenőrzés': '✓ Preflight checks',
    '● Nyers rögzítés indítása': '● Start raw recording',
    '■ Nyers rögzítés lezárása': '■ Stop raw recording',
    '⇩ Nyers felvétel másolása': '⇩ Copy raw recording',
    'Nyers adatok: LiDAR + IMU, opcionálisan TF és Odometry. 1 GiB-os részek.\nA térképezés és a nyers rögzítés külön indul és külön áll le.\nA műveletek eredménye a Robot fül naplójában látható.': 'Raw data: LiDAR + IMU, plus TF and Odometry when available. 1 GiB parts.\nMapping and raw recording start and stop separately.\nResults appear in the Robot tab log.',
    'SZIMULÁCIÓ • csak a Dell gépen': 'SIMULATION • on the Dell only',
    'Külön ROS: 127.0.0.1:11321 • Gazebo: 11355\nAz üres világ robot nélkül is használható. A TRON1 modellhez válaszd ki a már telepített Gazebo launch fájlt.': 'Separate ROS: 127.0.0.1:11321 • Gazebo: 11355\nUse an empty world without the robot. For the TRON1 model, select its installed Gazebo launch file.',
    'Helyi workspace:': 'Local workspace:',
    'TRON1 Gazebo indítófájl:': 'TRON1 Gazebo launch file:',
    'Indítófájl kiválasztása': 'Choose launch file',
    '▷ Üres vagy kiválasztott világ': '▷ Empty or selected world',
    '▣ TRON1 szimuláció indítása': '▣ Start TRON1 simulation',
    '▤ Világfájl kiválasztása': '▤ Choose world file',
    '■ Szimuláció leállítása': '■ Stop simulation',
    'Indulási ellenőrzés: ': 'Preflight checks: ',
    'A robot és a laptop órája több mint 5 másodperccel eltér.': 'Robot and laptop clocks differ by more than 5 seconds.',
    'Az óra és az erőforrásadatok ellenőrizve. A részleteket nézd meg a naplóban.\n': 'Clock and resource data checked. See the log for details.\n',
    'A pontfelhőnéző hiányzik. A Dell termináljában: sudo apt install pcl-tools': 'Point cloud viewer is missing. In the Dell terminal: sudo apt install pcl-tools',
    'A szimuláció már fut.': 'Simulation is already running.',
    'Szimuláció indítása kérve; külön helyi ROS: 11321. Ellenőrizd a Gazebo ablakát.\n': 'Simulation launch requested; separate local ROS: 11321. Check the Gazebo window.\n',
    'Szimuláció leállítása kérve.\n': 'Simulation stop requested.\n',
    'Előbb zárd le az előző nyers felvételt.': 'Close the previous raw recording first.',
    'Már fut nyers adatrögzítő.': 'A raw recorder is already running.',
    'A nyers rögzítő hibával lépett ki; őrizd meg a fájlokat.': 'Raw recorder exited with an error; preserve the files.',
    'Nyers felvétel lezárva: ': 'Raw recording closed: ',
    'A roboton lévő nyers felvételmappa neve:': 'Raw recording folder name on robot:',
    'Kevés szabad tárhely vagy memória. Futtasd az indulási ellenőrzést.': 'Low free disk space or memory. Run preflight checks.',
    'Előbb állítsd le a szimulációt a Gazebo fülön.': 'Stop simulation in the Gazebo tab first.',
    # Tab names and the obstacle test world
    '▦ Akadályos tesztvilág': '▦ Obstacle test world',
    # Closing the window while navigation runs
    'A navigáció fut. Előbb: Navigáció fül → ⑥ Navigáció leállítása.': 'Navigation is running. First: Navigation tab → ⑥ Stop navigation.',
    'A navigáció fut. Leállítsam most (⑥)? Utána zárd be újra az ablakot.': 'Navigation is running. Stop it now (⑥)? Then close the window again.',
    # 1.6.1: clean close
    'Térképezés vagy felvétel fut. Előbb mentsd (⑥ Leállítás és mentés), különben elveszik.': 'Mapping or recording is running. Save it first (⑥ Stop and save), otherwise it is lost.',
    'Kilépés': 'Quit',
    'Leállítsam a navigációt és minden itt indított folyamatot, és kilépjek?\n\nA LimX vezérlőhöz nem nyúlok. A robotot a távirányítóval ültesd le.': 'Stop navigation and everything started here, then quit?\n\nThe LimX controller is not touched. Sit the robot down with the remote.',
    'Kilépés: a folyamatok leállítása…\n': 'Quitting: stopping processes…\n',
    'leállítás…': 'stopping…',
    # Robot clock sync
    'Óra szinkronizálása': 'Sync robot clock',
    'Előbb állítsd le a LiDAR-t, térképezést és nyers rögzítést.': 'Stop LiDAR, mapping and raw recording first.',
    'Az órák egyezése nem igazolható; próbáld újra.': 'Clock agreement could not be confirmed; retry.',
    'Óra ellenőrizve. A LiDAR újraindítható.\n': 'Clock checked. LiDAR can be restarted.\n',
    # LiDAR stop and the live proximity monitor
    'LiDAR leállítása': 'Stop LiDAR',
    'Élő közelségfigyelő': 'Live proximity monitor',
    'CSAK JELZÉS – nem állítja meg a robotot': 'INDICATION ONLY – does not stop the robot',
    'Élő figyelés indítása': 'Start live monitoring',
    '● friss adat érkezik': '● fresh data received',
    '○ szándékosan leállítva': '○ intentionally stopped',
    '! nincs friss adat / leállt': '! no fresh data / stopped',
    '! ellenőrzés sikertelen / állapot ismeretlen': '! check failed / state unknown',
    '! Nincs érvényes LiDAR-mérés': '! No valid LiDAR measurement',
    'Legközelebbi mért felület: %.2f m (szenzorközépponttól)': 'Nearest measured surface: %.2f m (from sensor center)',
    '… leállítás': '… stopping',
    'leállt (%s)': 'stopped (%s)',
    'Előbb állítsd le a térképezést és a nyers rögzítést.': 'Stop mapping and raw recording first.',
    'A LiDAR leállása nem igazolható.': 'LiDAR shutdown could not be confirmed.',
    'LiDAR-középponttól mért távolság, minden irányban. A padló és a robot teste is mérés lehet. A 0,5 méternél közelebbi pontokat kihagyja.': 'Distance from LiDAR center in all directions. Floor and robot body may appear. Points closer than 0.5 m are excluded.',
    'Ez még nem akadálymentességi igazolás. Irány, talajszűrés, robotméret és fékút kalibrálása szükséges.': 'This does not establish a clear path. Direction, ground filtering, robot dimensions and stopping distance need calibration.',
    # Stop all
    '■ Minden folyamat leállítása és mentés': '■ Stop all processes and save',
    # Campus Heart / WF_TRON1B simulation
    'Helyi ROS master: 127.0.0.1:11321': 'Local ROS master: 127.0.0.1:11321',
    '▷ Campus Heart indítása (WF_TRON1B)': '▷ Start Campus Heart (WF_TRON1B)',
    # 1.7.1: Campus Heart world choice (V3 world made from the real map)
    'Campus Heart világ:': 'Campus Heart world:',
    'Campus Heart V3 (a valódi térképből)': 'Campus Heart V3 (from the real map)',
    'Campus Heart (régi Gazebo modell)': 'Campus Heart (old Gazebo model)',
    'A Campus Heart V3 világ hiányzik:': 'The Campus Heart V3 world is missing:',
    '▷ WF_TRON1B indítása (Isaac Lab)': '▷ Start WF_TRON1B (Isaac Lab)',
    'A WF_TRON1B gomb az üres tesztpályát és az rqt vezérlést indítja.': 'The WF_TRON1B button opens the empty test world and rqt steering.',
    # Gazebo worlds and the RViz view
    '▷ Világ indítása ROBOT NÉLKÜL': '▷ Start world WITHOUT ROBOT',
    '▦ Akadályos világ ROBOT NÉLKÜL': '▦ Obstacle world WITHOUT ROBOT',
    'Telepített Gazebo-indítók keresése': 'Find installed Gazebo launches',
    'Nem találtam Gazebo launch fájlt. Ellenőrizd a workspace útvonalát.': 'No Gazebo launch found. Check the workspace path.',
    'Válaszd ki a TRON1 indítójának sorszámát:': 'Select the number of the TRON1 launch:',
    'RViz alapnézet visszaállítása': 'Reset RViz live view',
    'A következő RViz indítás a TRON1 élő pontfelhőnézetét használja.\n': 'Next RViz launch will use the TRON1 live point cloud view.\n',
    'Nincs friss térképpontfelhő. Ellenőrizd a kapcsolatot, majd indítsd el a LiDAR-t és a térképezést.': 'No fresh mapped cloud. Check connection, then start LiDAR and mapping.',
    'A TRON1 modellhez a TRON1 szimuláció indítása gombot használd. A modell saját launch fájlja határozza meg a világát.': 'Use Start TRON1 simulation for the model. Its launch file determines the world.',
    # Campus Heart A→B navigation and the walking person
    'Gazebo leállítása…': 'Stopping Gazebo…',
    'A szimuláció fut.': 'Simulation is running.',
    'A szimuláció áll.': 'Simulation is idle.',
    'A szimuláció leállt.': 'Simulation stopped.',
    'A szimuláció hibával leállt. Nézd meg a naplót.': 'Simulation exited with an error. Check the log.',
    'Nem sikerült leállítani a szimulációt.': 'Could not stop the simulation.',
    'Jelenlegi hely mentése kezdőpontként': 'Save current position as start',
    'A→B navigáció indítása': 'Start A→B navigation',
    'Előbb indítsd el a Campus Heart szimulációt.': 'Start the Campus Heart simulation first.',
    'A Campus Heart kezdőpontja mentve.': 'Campus Heart start position saved.',
    'Nem sikerült beolvasni a robot helyét a Gazebóból.': 'Could not read the robot position from Gazebo.',
    '■ Navigáció megállítása': '■ Stop navigation',
    'A navigáció nem fut.': 'Navigation is not running.',
    'Nem sikerült megállítani a navigációt.': 'Could not stop the navigation.',
    'Sétáló ember útvonala (m):': 'Walking person route (m):',
    'seb. m/s': 'speed m/s',
    '▷ Sétáló ember': '▷ Walking person',
    '■ Ember megállítása': '■ Stop person',
    '✕ Ember eltüntetése': '✕ Remove person',
    'A sétáló ember nem állt meg. Próbáld újra.': 'The walking person did not stop. Try again.',
    'Sétáló ember eltüntetése kérve.': 'Removing the walking person.',
    '… eltüntetés': '… removing',
    '■ megállt, akadályként ott áll': '■ stopped, standing there as an obstacle',
    '○ eltüntetve': '○ removed',
    'Előbb indítsd el az A→B navigációt.': 'Start the A→B navigation first.',
    'A sétáló ember már fut. Új útvonalhoz előbb állítsd meg.': 'The walking person is already running. Stop it first for a new route.',
    'Sétáló ember indítva.': 'Walking person started.',
    '● sétál': '● walking',
    '! hibával leállt: ': '! stopped with an error: ',
    'A sétáló ember minden mezőjébe számot írj.': 'Every walker field must be a number.',
    'A sétálás sebessége 0,1 és 1,5 m/s között lehet.': 'Walking speed must be between 0.1 and 1.5 m/s.',
    'A két pont legalább 0,5 m-re legyen egymástól.': 'The two walker points must be at least 0.5 m apart.',
    'A navigáció megállítva: a robot lassít és áll.\n': 'Navigation stopped: the robot slows down and stands.\n',
    # 1.5.7: clock check, survey, 2D map from PCD, start countdown
    '⌕  Felmérés': '⌕  Survey',
    '▦ 2D térkép PCD-ből (pgm + yaml)': '▦ 2D map from PCD (pgm + yaml)',
    'Robotóra': 'Robot clock',
    '! robotóra eltér': '! robot clock is off',
    'A robot órája: ': 'Robot clock: ',
    'Eltérés a Dell órájától: ': 'Difference from the Dell clock: ',
    'A FAST-LIO és a felvételek időbélyegei így hibásak lesznek; a térképezés nem is indulna.': 'FAST-LIO and recording timestamps would be wrong; mapping would refuse to start.',
    'Igen: óra szinkronizálása most (a jelszót a megnyíló terminál kéri), utána a LiDAR magától indul.\nNem: LiDAR indítása így is.\nMégse: semmi nem indul.': 'Yes: sync the robot clock now (the terminal asks for the password), then LiDAR starts automatically.\nNo: start LiDAR anyway.\nCancel: nothing starts.',
    'Robotóra rendben (eltérés: %.1f s).\n': 'Robot clock OK (difference: %.1f s).\n',
    'LiDAR indítása szinkronizálás után.\n': 'Starting LiDAR after clock sync.\n',
    'Felmérés fut (kb. 30–60 mp)…': 'Survey running (about 30–60 s)…',
    'Felmérés (csak olvas, nem indít és nem állít le semmit)': 'Survey (read-only, starts or stops nothing)',
    'ROS központ': 'ROS master',
    'Odometria': 'Odometry',
    'Pontfelhő (3D)': 'Point cloud (3D)',
    'Sebességparancs (Twist)': 'Velocity command (Twist)',
    'nem található a ROS-gráfban': 'not found in the ROS graph',
    'A ROS központ nem érhető el. Előbb indítsd el (②).': 'ROS master is unreachable. Start it first (②).',
    'Sebességparancs-topic nincs; ez a program nem is küld mozgásparancsot.': 'No velocity command topic; this program never sends motion commands.',
    'Teljes jelentés: ': 'Full report: ',
    'A felmérés nem adott eredményt: ': 'The survey returned no result: ',
    '2D térkép készül; nagy PCD-nél több perc…': 'Building 2D map; several minutes for a large PCD…',
    '2D térkép kész': '2D map ready',
    'Térkép-előnézet': 'Map preview',
    'fekete: akadály • fehér: mért padló • szürke: ismeretlen • (0,0) = a térképezés kezdőpontja': 'black: obstacle • white: measured floor • grey: unknown • (0,0) = mapping start point',
    'Állj meg a kezdőponton': 'Stand still at the start point',
    'A robot álljon mozdulatlanul a kezdőponton.\nFAST-LIO indul: %d mp': 'The robot must stand still at the start point.\nFAST-LIO starts in: %d s',
    'FAST-LIO indul. Maradj mozdulatlanul…': 'FAST-LIO is starting. Stay still…',
    'FAST-LIO fut. Még néhány másodpercig maradj mozdulatlanul…': 'FAST-LIO is running. Stay still a few more seconds…',
    'Mehet: a térképezés fut. Lassan, egyenletesen haladj.\n': 'Go: mapping is running. Move slowly and steadily.\n',
    'Mégse': 'Cancel',
    'Térképezés megszakítva; semmi nem indult.': 'Mapping cancelled; nothing was started.',
}
# Long Navigation tab texts are shared with nav_panel.py (one source). Short status words
# (nincs, tiltva, ...) stay out: translate_existing() would replace them inside other log lines.
# Entries written above win over the shared ones.
from nav_panel import TEXTS_EN as _NAV_TEXTS

TRANSLATIONS = {**{k: v for k, v in _NAV_TEXTS.items() if len(k) > 12}, **TRANSLATIONS}
REVERSE = {v: k for k, v in TRANSLATIONS.items()}


# ---------------------------------------------------------------------------------------------------
# 4. Small pure helpers (no Tk), unit-tested in test_*.py
# ---------------------------------------------------------------------------------------------------
def close_action(running, recording, busy):
    """'quit' (nothing to stop), 'ask' (stop everything, then quit) or 'refuse' (unsaved recording)."""
    if recording:
        return 'refuse'
    if running or busy:
        return 'ask'
    return 'quit'


def tr(text):
    """Text in the current language. Accepts either language as input (via REVERSE), so a text
    can be translated again after a language switch.
    """
    canonical = REVERSE.get(text, text)
    return TRANSLATIONS.get(canonical, canonical) if LANGUAGE == 'en' else canonical


def translate_existing(text, language):
    # Single-pass replacement avoids re-translating overlapping phrases.
    """Translate every known phrase inside a longer text (log contents, status lines) into `language`.
    Longest phrases first, in a single pass, so a short phrase never breaks a longer one.
    """
    table = TRANSLATIONS if language == 'en' else REVERSE
    table = {k: v for k, v in table.items() if k != v}
    # The formatted process status includes a numeric exit code.
    table.update({'○ leállt (': '○ stopped ('} if language == 'en' else {'○ stopped (': '○ leállt ('})
    pattern = re.compile('|'.join(re.escape(k) for k in sorted(table, key=len, reverse=True)))
    return pattern.sub(lambda m: table[m.group(0)], text)


def clock_offset(robot_epoch, before, after):
    """Robot minus Dell clock (s) and the worst-case uncertainty from the SSH round trip."""
    return robot_epoch - (before + after) / 2, (after - before) / 2


def clock_ok(offset, uncertainty, limit=CLOCK_LIMIT):
    """True if the robot clock is surely within `limit` seconds of the Dell clock."""
    return abs(offset) + uncertainty <= limit


# Survey result rows: probe key -> label (Hungarian; translated by tr()).
SURVEY_LABELS = [
    ('master', 'ROS központ'),
    ('odometry', 'Odometria'),
    ('tf', 'TF'),
    ('cloud', 'Pontfelhő (3D)'),
    ('imu', 'IMU'),
    ('velocity', 'Sebességparancs (Twist)'),
]


def survey_text(items):
    """Readable survey summary from robot_probe.summarize() items."""
    found = {key: (ok, detail) for key, ok, detail in items}
    if not found.get('master', (False, ''))[0]:
        return '✘ ' + tr('A ROS központ nem érhető el. Előbb indítsd el (②).')
    lines = []
    for key, label in SURVEY_LABELS:
        if key not in found:
            continue
        ok, detail = found[key]
        if key == 'master':
            lines.append('✔ ' + tr(label))
            continue
        detail = tr('nem található a ROS-gráfban') if detail == 'NONE' else detail
        lines.append(('✔ ' if ok else '✘ ') + tr(label) + ': ' + detail)
    if not found.get('velocity', (True, ''))[0]:
        lines.append('   ' + tr('Sebességparancs-topic nincs; ez a program nem is küld mozgásparancsot.'))
    return '\n'.join(lines)


def format_offset(offset):
    """Human-readable clock offset; a 1970 robot clock is decades off."""
    size = abs(offset)
    sign = '+' if offset >= 0 else '-'
    if size < 120:
        return '%s%.1f s' % (sign, size)
    if size < 2 * 86400:
        return '%s%.1f h' % (sign, size / 3600)
    if size < 730 * 86400:
        return '%s%.0f d' % (sign, size / 86400)
    return '%s%.1f y' % (sign, size / (365.25 * 86400))


def scrollable_tab(notebook, padding):
    """A notebook page whose content scrolls when the window is shorter than the content.

    Returns (page, inner): add `page` to the notebook, put widgets into `inner`.
    The inner frame always takes the full page width (responsive), only height scrolls."""
    page = ttk.Frame(notebook)
    canvas = tk.Canvas(page, highlightthickness=0, background='#eef3f8')
    bar = ttk.Scrollbar(page, orient='vertical', command=canvas.yview)
    inner = ttk.Frame(canvas, padding=padding)
    window = canvas.create_window((0, 0), window=inner, anchor='nw')
    canvas.configure(yscrollcommand=bar.set)

    def fit(_=None):
        """Keep the inner frame as wide as the page; show the scrollbar only when needed."""
        canvas.itemconfigure(window, width=canvas.winfo_width())
        needed = inner.winfo_reqheight()
        canvas.itemconfigure(window, height=max(needed, canvas.winfo_height()))
        canvas.configure(scrollregion=(0, 0, canvas.winfo_width(), max(needed, canvas.winfo_height())))
        if needed > canvas.winfo_height():
            bar.pack(side='right', fill='y')
        else:
            bar.pack_forget()

    inner.bind('<Configure>', fit)
    canvas.bind('<Configure>', fit)
    canvas.pack(side='left', fill='both', expand=True)

    def wheel(event):
        """Mouse wheel scrolls the page (only when the content is taller than the window)."""
        if inner.winfo_reqheight() <= canvas.winfo_height():
            return
        step = -1 if (getattr(event, 'num', 0) == 4 or getattr(event, 'delta', 0) > 0) else 1
        canvas.yview_scroll(step * 3, 'units')

    def bind_wheel(_):
        """Bind the wheel to this page when the mouse enters it (each tab has its own canvas)."""
        for seq in ('<Button-4>', '<Button-5>', '<MouseWheel>'):
            canvas.bind_all(seq, wheel)

    page.bind('<Enter>', bind_wheel)
    return page, inner


def fit_window(root, width=1200, height=820):
    """Open the window inside the visible screen (laptop / small screens / two monitors)."""
    sw, sh = root.winfo_screenwidth(), root.winfo_screenheight()
    if sw > 2.2 * sh:  # two monitors side by side reported as one wide screen
        sw = sw // 2
    w, h = min(width, sw - 40), min(height, sh - 90)
    root.geometry('%dx%d+%d+%d' % (w, h, max(0, (sw - w) // 2), 20))
    root.minsize(min(820, w), min(520, h))


# ---------------------------------------------------------------------------------------------------
# 5. The application window
# ---------------------------------------------------------------------------------------------------
class App:
    """The main window and every action of the Robot, Data and Simulation tabs.

    Important state:
      processes / process_logs  long-running ssh processes (core, lidar, mapping, bag) and their logs
      busy                      a task() is running (only one at a time)
      pending / bag_pending     a recording that still has to be stopped and saved
      expected_stops            processes we stopped on purpose (shown as ○, not as an error)
      status                    StringVar per step button (connection, core, lidar, ...)
    """

    def __init__(self, root):
        """Load the saved settings, build all tabs, then start the event pump and the 5 s health monitor."""
        self.root = root
        root.title(version_banner() + ' • Jenna • HU / EN')
        fit_window(root)
        self.events = queue.Queue()
        self.processes = {}
        self.process_logs = {}
        self.terminal_language = 'hu'
        self.busy = False
        self.stopping = False
        self.expected_stops = set()
        self.monitor_enabled = False
        self.monitor_busy = False
        self.seen_live = set()
        self.saved = None
        self.pending = None
        self.bag_pending = None
        self.bag_saved = None
        self.sim_process = None
        self.sim_stop_process = None
        self.sim_stop_lock = threading.Lock()
        self.sim_launch_dir = None
        self.campus_world = None
        self.campus_navigation = False
        self.campus_position_pending = False
        self.walker_process = None
        self.walker_log = None
        self.walker_mode = None
        self.status = {}
        self.buttons = {}
        self.pending_offer = None
        self.chain_next = None
        self.countdown_window = None
        self.countdown_cancel = threading.Event()
        self.map_preview_image = None
        data = {}
        try:
            data = json.loads(CONFIG.read_text())
        except (OSError, ValueError):
            pass
        global LANGUAGE
        LANGUAGE = data.get('language', 'hu')
        if LANGUAGE not in ('hu', 'en'):
            LANGUAGE = 'hu'
        self.language = tk.StringVar(value='Magyar' if LANGUAGE == 'hu' else 'English')
        self.ip = tk.StringVar(value=data.get('ip', '10.192.1.3'))
        self.name = tk.StringVar(value='Jenna_test_' + time.strftime('%Y%m%d_%H%M%S'))
        self.destination = tk.StringVar(
            value=data.get('destination', str(Path.home() / 'Documents/TRON_maps'))
        )
        self.sim_workspace = tk.StringVar(value=data.get('sim_workspace', str(Path.home() / 'limx_ws')))
        self.sim_launch = tk.StringVar(value=data.get('sim_launch', ''))
        self.sim_world = tk.StringVar(value='')
        self.campus_starts = data.get('campus_starts', {})
        # 1.7.1: which Campus Heart world the Gazebo buttons use: 'v3' (made from the real map) or 'old'.
        self.campus_world_choice = tk.StringVar(
            value=data.get('campus_world_choice', 'v3') if data.get('campus_world_choice') in ('v3', 'old') else 'v3'
        )
        self.rviz_config = tk.StringVar(value=data.get('rviz', ''))
        # Look: light blue-grey theme, large title, the three button state styles from nav_panel.
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('TFrame', background='#eef3f8')
        style.configure('TLabel', background='#eef3f8', font=('DejaVu Sans', 10))
        style.configure('TButton', font=('DejaVu Sans', 10), padding=8)
        style.configure('Title.TLabel', font=('DejaVu Sans', 23, 'bold'), foreground='#173b66')
        style.configure('Sub.TLabel', foreground='#4b6278')
        from nav_panel import setup_button_styles, button_style

        setup_button_styles(style)
        ttk.Label(root, text=version_banner(), font=('DejaVu Sans', 11, 'bold'), padding=(16, 8)).pack(
            anchor='w'
        )
        # Tabs (each one scrolls if the window is small).
        tabs = ttk.Notebook(root)
        tabs.pack(fill='both', expand=True)
        outer_page, outer = scrollable_tab(tabs, 16)
        tools_page, tools = scrollable_tab(tabs, 20)
        sim_page, simulation = scrollable_tab(tabs, 20)
        nav_page, navigation = scrollable_tab(tabs, 16)
        tabs.add(outer_page, text=tr('Robot • térképezés'))
        tabs.add(nav_page, text=tr('Navigáció • A→B'))
        tabs.add(tools_page, text=tr('Adatok • ellenőrzés'))
        tabs.add(sim_page, text=tr('Szimuláció • Gazebo'))
        self.tabs = tabs
        self.tab_labels = [
            'Robot • térképezés',
            'Navigáció • A→B',
            'Adatok • ellenőrzés',
            'Szimuláció • Gazebo',
        ]
        from nav_panel import NavPanel

        # Navigation tab: a separate class (nav_panel.py); it reads the language through the lambda.
        self.nav = NavPanel(self, navigation, lambda: LANGUAGE)
        # ---- Robot • mapping tab ----
        # Settings row (IP, SSH, refresh, terminal, map folder) and language / clock / survey row.
        ttk.Label(outer, text='◉  TRON Control', style='Title.TLabel').pack(anchor='w')
        ttk.Label(
            outer, text=tr('Kapcsolódás → LiDAR → térképezés → mentés → másolás'), style='Sub.TLabel'
        ).pack(anchor='w', pady=(0, 12))
        settings = ttk.Frame(outer)
        settings.pack(fill='x')
        language_row = ttk.Frame(outer)
        language_row.pack(fill='x', pady=(6, 0))
        ttk.Button(language_row, text=tr('Óra szinkronizálása'), command=self.sync_clock).pack(side='right')
        ttk.Button(language_row, text=tr('⌕  Felmérés'), command=self.survey).pack(side='right', padx=8)
        stopbar = ttk.Frame(outer)
        stopbar.pack(fill='x', pady=5)
        ttk.Button(stopbar, text=tr('■ Minden folyamat leállítása és mentés'), command=self.stop_all).pack(
            side='left'
        )
        ttk.Label(language_row, text='Nyelv / Language:').pack(side='left')
        picker = ttk.Combobox(
            language_row, textvariable=self.language, values=['Magyar', 'English'], state='readonly', width=12
        )
        picker.pack(side='left', padx=8)
        picker.bind('<<ComboboxSelected>>', self.change_language)
        ttk.Label(settings, text='Robot IP:').pack(side='left')
        ttk.Entry(settings, textvariable=self.ip, width=16).pack(side='left', padx=8)
        ttk.Button(settings, text=tr('⚿  SSH beállítása'), command=self.setup_ssh).pack(side='left')
        ttk.Button(settings, text=tr('↻  Állapot frissítése'), command=self.refresh).pack(side='left', padx=8)
        ttk.Button(settings, text=tr('▣  Robot terminál'), command=self.robot_terminal).pack(
            side='left', padx=4
        )
        ttk.Button(language_row, text=tr('LiDAR leállítása'), command=self.stop_lidar).pack(
            side='right', padx=8
        )
        ttk.Button(settings, text=tr('▤  Térképmappa'), command=self.open_folder).pack(side='right')
        ttk.Label(
            outer,
            text=tr('Jelszó: az SSH beállítása gomb termináljában. Gépeléskor nem látszanak karakterek.'),
            style='Sub.TLabel',
        ).pack(anchor='w', pady=(8, 0))
        ttk.Label(
            outer,
            text=tr(
                'A ROS, LiDAR és FAST-LIO egyszerre fut. A külön naplóterminálok bezárása nem állítja le őket.'
            ),
            style='Sub.TLabel',
        ).pack(anchor='w')
        # Step buttons ① ... ⑦: (status key, title, description, action).
        grid = ttk.Frame(outer)
        grid.pack(fill='x', pady=12)
        rows = [
            ('connection', tr('①  Kapcsolat ellenőrzése'), tr('SSH és robotóra ellenőrzése.'), self.check),
            (
                'core',
                tr('②  ROS központ indítása'),
                tr('A LiDAR külön ROS központja: 10.192.1.3:11311.'),
                lambda: self.start('core'),
            ),
            (
                'lidar',
                tr('③  LiDAR indítása'),
                tr('Livox MID-360 • pontfelhő és IMU.'),
                lambda: self.start('lidar'),
            ),
            (
                'mapping',
                tr('④  Térképezés indítása'),
                tr('FAST-LIO • minden felvétel külön mappába kerül.'),
                lambda: self.start('mapping'),
            ),
            (
                'rviz',
                tr('⑤  Élő térkép megnyitása'),
                tr('RViz a Dell gépen; a mentett beállítás kiválasztható.'),
                self.rviz,
            ),
            (
                'save',
                tr('⑥  Leállítás és mentés'),
                tr('Csak az itt indított FAST-LIO-t állítja le szabályosan.'),
                self.stop_mapping,
            ),
            (
                'copy',
                tr('⑦  Mentett térkép másolása'),
                tr('Ellenőrzött másolat a Dellre, SHA-256 összehasonlítással.'),
                self.copy_map,
            ),
        ]
        for i, (key, title, desc, action) in enumerate(rows):
            btn = ttk.Button(grid, text=title, command=action, width=31)
            btn.grid(row=i, column=0, sticky='ew', pady=3)
            self.buttons[key] = btn
            ttk.Label(grid, text=desc).grid(row=i, column=1, sticky='w', padx=12)
            var = tk.StringVar(value=tr('— nincs ellenőrizve'))
            self.status[key] = var
            label = ttk.Label(grid, textvariable=var, width=25, foreground='#666666')
            label.grid(row=i, column=2, sticky='w')
            # the button itself shows its state too (amber running, green OK, red error)
            var.trace_add(
                'write',
                lambda *args, v=var, w=label, b=btn: (
                    w.configure(foreground=status_color(v.get())),
                    b.configure(style=button_style(v.get())),
                ),
            )
            if key in ('core', 'lidar', 'mapping'):
                ttk.Button(
                    grid, text=tr('▣ Napló'), command=lambda k=key: self.open_process_terminal(k)
                ).grid(row=i, column=3, padx=4)
        grid.columnconfigure(1, weight=1)
        # Map name and copy destination, then the operation line, progress bar and log.
        files = ttk.Frame(outer)
        files.pack(fill='x')
        ttk.Label(files, text=tr('Új térkép neve:')).grid(row=0, column=0, sticky='w')
        ttk.Entry(files, textvariable=self.name, width=40).grid(row=0, column=1, sticky='ew', padx=8, pady=4)
        ttk.Label(files, text=tr('Másolás célja:')).grid(row=1, column=0, sticky='w')
        ttk.Entry(files, textvariable=self.destination).grid(row=1, column=1, sticky='ew', padx=8)
        ttk.Button(files, text=tr('Tallózás…'), command=self.choose_folder).grid(row=1, column=2)
        ttk.Button(files, text=tr('RViz-beállítás…'), command=self.choose_rviz).grid(row=0, column=2)
        files.columnconfigure(1, weight=1)
        ttk.Button(outer, text=tr('RViz alapnézet visszaállítása'), command=self.reset_rviz).pack(anchor='e')
        ttk.Label(
            outer,
            text=tr('Mentés: egy PCD a leállításkor; addig RAM-ban gyűlik. Először rövid próba.'),
            foreground='#8b5615',
        ).pack(anchor='w', pady=(10, 4))
        self.operation = tk.StringVar(value='')
        ttk.Label(outer, textvariable=self.operation, foreground='#946200').pack(anchor='w')
        self.progress = ttk.Progressbar(outer, mode='indeterminate')
        self.progress.pack(fill='x', pady=4)
        ttk.Label(
            outer, text=tr('Napló • a zöld állapotot a ROS ellenőrzése igazolja, nem pusztán a gombnyomás.')
        ).pack(anchor='w')
        self.log = tk.Text(
            outer, height=8, bg='#122338', fg='#d7e8f8', font=('DejaVu Sans Mono', 9), wrap='word'
        )
        self.log.pack(fill='both', expand=True, pady=5)
        # Session log file (everything shown in the log box is also written here).
        self.log_dir = Path.home() / '.local/state/tron-control'
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.logfile = self.log_dir / ('session_' + time.strftime('%Y%m%d_%H%M%S') + '.log')
        self.emit(
            'log',
            tr(
                'Első használat: SSH beállítása, majd Kapcsolat ellenőrzése. A jelszót nem tároljuk.\nA már meglévő Jenna_test_map.pcd másolásához a 7. gombot válaszd.\n'
            ),
        )
        # ---- Data • checks tab ----
        ttk.Label(tools, text=tr('Adatok és indulási ellenőrzés'), style='Title.TLabel').pack(
            anchor='w', pady=8
        )
        for label, action in [
            ('▣ Mentett pontfelhő megnyitása', self.open_pcd),
            ('✓ Indulási ellenőrzés', self.preflight),
            ('● Nyers rögzítés indítása', self.start_bag),
            ('■ Nyers rögzítés lezárása', self.stop_bag),
            ('⇩ Nyers felvétel másolása', self.copy_bag),
            ('▦ 2D térkép PCD-ből (pgm + yaml)', self.make_2d_map),
        ]:
            ttk.Button(tools, text=tr(label), command=action, width=40).pack(anchor='w', pady=6)
        self.status['bag'] = tk.StringVar(value=tr('— nincs ellenőrizve'))
        bag_label = ttk.Label(tools, textvariable=self.status['bag'], foreground='#666666')
        bag_label.pack(anchor='w')
        self.status['bag'].trace_add(
            'write', lambda *args: bag_label.configure(foreground=status_color(self.status['bag'].get()))
        )
        ttk.Button(tools, text=tr('▣ Napló'), command=lambda: self.open_process_terminal('bag')).pack(
            anchor='w', pady=8
        )
        ttk.Label(
            tools,
            text=tr(
                'Nyers adatok: LiDAR + IMU, opcionálisan TF és Odometry. 1 GiB-os részek.\nA térképezés és a nyers rögzítés külön indul és külön áll le.\nA műveletek eredménye a Robot fül naplójában látható.'
            ),
            wraplength=950,
        ).pack(anchor='w', pady=12)
        # ---- Simulation • Gazebo tab ----
        ttk.Label(simulation, text=tr('SZIMULÁCIÓ • csak a Dell gépen'), style='Title.TLabel').pack(
            anchor='w', pady=10
        )
        # Kept at the top so stopping never needs scrolling or a taller window.
        stop_row = ttk.Frame(simulation)
        stop_row.pack(anchor='w', pady=(0, 10))
        self.sim_stop_button = ttk.Button(
            stop_row, text=tr('■ Szimuláció leállítása'), command=self.stop_simulation, width=40
        )
        self.sim_stop_button.pack(side='left')
        self.sim_status = tk.StringVar()
        ttk.Label(stop_row, textvariable=self.sim_status).pack(side='left', padx=10)
        self.sim_stop_progress = ttk.Progressbar(stop_row, mode='indeterminate', length=90)
        ttk.Label(simulation, text=tr('Helyi ROS master: 127.0.0.1:11321')).pack(anchor='w', pady=10)
        ttk.Label(simulation, text=tr('Helyi workspace:')).pack(anchor='w')
        ttk.Entry(simulation, textvariable=self.sim_workspace, width=85).pack(anchor='w', pady=5)
        ttk.Button(
            simulation,
            text=tr('▷ WF_TRON1B indítása (Isaac Lab)'),
            command=lambda: self.start_simulation(wheelfoot=True),
            width=40,
        ).pack(anchor='w', pady=5)
        # 1.7.1: world choice for the Campus Heart buttons below.
        world_row = ttk.Frame(simulation)
        world_row.pack(anchor='w', pady=(5, 0))
        ttk.Label(world_row, text=tr('Campus Heart világ:')).pack(side='left')
        for value, label in (
            ('v3', tr('Campus Heart V3 (a valódi térképből)')),
            ('old', tr('Campus Heart (régi Gazebo modell)')),
        ):
            ttk.Radiobutton(
                world_row,
                text=label,
                value=value,
                variable=self.campus_world_choice,
                command=self.campus_world_changed,
            ).pack(side='left', padx=(10, 0))
        # Campus Heart: start, save start position, stop navigation.
        campus_row = ttk.Frame(simulation)
        campus_row.pack(anchor='w', pady=5)
        ttk.Button(
            campus_row,
            text=tr('▷ Campus Heart indítása (WF_TRON1B)'),
            command=lambda: self.start_simulation(campus_heart=True),
            width=40,
        ).pack(side='left')
        ttk.Button(
            campus_row, text=tr('Jelenlegi hely mentése kezdőpontként'), command=self.save_campus_start
        ).pack(side='left', padx=(10, 0))
        ttk.Button(
            campus_row,
            text=tr('A→B navigáció indítása'),
            command=lambda: self.start_simulation(campus_heart=True, navigation=True),
        ).pack(side='left', padx=(10, 0))
        ttk.Button(
            campus_row, text=tr('■ Navigáció megállítása'), command=self.cancel_campus_navigation
        ).pack(side='left', padx=(10, 0))
        from local_tools import WALKER_DEFAULT, WALKER_DEFAULT_V3

        # Walking person: route x1 y1 -> x2 y2 and speed.
        walker_row = ttk.Frame(simulation)
        walker_row.pack(anchor='w', pady=5)
        ttk.Label(walker_row, text=tr('Sétáló ember útvonala (m):')).pack(side='left')
        self.walker_fields = []
        walker_default = WALKER_DEFAULT_V3 if self.campus_world_choice.get() == 'v3' else WALKER_DEFAULT
        for label, value in zip(('x1', 'y1', 'x2', 'y2', tr('seb. m/s')), walker_default):
            ttk.Label(walker_row, text=label).pack(side='left', padx=(8, 2))
            field = tk.StringVar(value='%g' % value)
            ttk.Entry(walker_row, textvariable=field, width=6).pack(side='left')
            self.walker_fields.append(field)
        ttk.Button(walker_row, text=tr('▷ Sétáló ember'), command=self.start_walker).pack(
            side='left', padx=(12, 0)
        )
        ttk.Button(walker_row, text=tr('■ Ember megállítása'), command=self.stop_walker).pack(
            side='left', padx=(6, 0)
        )
        ttk.Button(walker_row, text=tr('✕ Ember eltüntetése'), command=self.remove_walker).pack(
            side='left', padx=(6, 0)
        )
        self.walker_status = tk.StringVar()
        ttk.Label(walker_row, textvariable=self.walker_status).pack(side='left', padx=10)
        ttk.Label(
            simulation, text=tr('A WF_TRON1B gomb az üres tesztpályát és az rqt vezérlést indítja.')
        ).pack(anchor='w', pady=5)
        ttk.Label(simulation, text=tr('TRON1 Gazebo indítófájl:')).pack(anchor='w')
        ttk.Entry(simulation, textvariable=self.sim_launch, width=85).pack(anchor='w', pady=5)
        ttk.Button(
            simulation, text=tr('Telepített Gazebo-indítók keresése'), command=self.find_sim_launch
        ).pack(anchor='w', pady=5)
        ttk.Button(simulation, text=tr('Indítófájl kiválasztása'), command=self.pick_sim_launch).pack(
            anchor='w', pady=5
        )
        for label, action in [
            ('▷ Világ indítása ROBOT NÉLKÜL', lambda: self.start_simulation(False)),
            ('▣ TRON1 szimuláció indítása', lambda: self.start_simulation(True)),
            ('▤ Világfájl kiválasztása', self.pick_world),
            ('▦ Akadályos világ ROBOT NÉLKÜL', self.training_world),
        ]:
            ttk.Button(simulation, text=tr(label), command=action, width=40).pack(anchor='w', pady=5)
        ttk.Label(
            simulation,
            text=tr(
                'A TRON1 modellhez a TRON1 szimuláció indítása gombot használd. A modell saját launch fájlja határozza meg a világát.'
            ),
            wraplength=950,
        ).pack(anchor='w', pady=5)
        ttk.Label(simulation, textvariable=self.sim_world, wraplength=950).pack(anchor='w')
        # ---- Live proximity tab (information only, never a permission to move) ----
        proximity_page, proximity = scrollable_tab(tabs, 12)
        tabs.add(proximity_page, text=tr('Élő közelségfigyelő'))
        self.proximity_text = tk.StringVar(value=tr('— nincs ellenőrizve'))
        ttk.Label(proximity, text=tr('CSAK JELZÉS – nem állítja meg a robotot'), foreground='#c62828').pack(
            anchor='w', pady=10
        )
        ttk.Label(
            proximity,
            text=tr(
                'LiDAR-középponttól mért távolság, minden irányban. A padló és a robot teste is mérés lehet. A 0,5 méternél közelebbi pontokat kihagyja.'
            ),
            wraplength=900,
        ).pack(anchor='w', pady=10)
        self.proximity_label = ttk.Label(proximity, textvariable=self.proximity_text)
        self.proximity_label.pack(anchor='w', pady=10)
        ttk.Button(proximity, text=tr('Élő figyelés indítása'), command=self.enable_monitor).pack(
            anchor='w', pady=8
        )
        ttk.Label(
            proximity,
            text=tr(
                'Ez még nem akadálymentességi igazolás. Irány, talajszűrés, robotméret és fékút kalibrálása szükséges.'
            ),
            wraplength=900,
        ).pack(anchor='w')
        # Start the background loops and handle the window close button.
        self.root.after(5000, self.monitor_tick)
        root.protocol('WM_DELETE_WINDOW', self.close)
        self.pump()

    def change_language(self, event=None):
        """Language switch: re-translate every widget text, tab title, status line and the log in place,
        then save the choice.
        """
        global LANGUAGE
        LANGUAGE = 'en' if self.language.get() == 'English' else 'hu'

        def update(widget):
            """Recursively translate the "text" option of a widget and all its children."""
            try:
                value = widget.cget('text')
                if value:
                    widget.configure(text=translate_existing(str(value), LANGUAGE))
            except tk.TclError:
                pass
            for child in widget.winfo_children():
                update(child)

        update(self.root)
        for i, label in enumerate(self.tab_labels):
            self.tabs.tab(i, text=tr(label))
        for value in self.status.values():
            value.set(translate_existing(value.get(), LANGUAGE))
        # Translate app-generated historical log phrases; raw ROS/SSH output stays original.
        old = self.log.get('1.0', 'end-1c')
        self.log.delete('1.0', 'end')
        self.log.insert('1.0', translate_existing(old, LANGUAGE))
        self.log.see('end')
        self.persist()

    def emit(self, *e):
        """Thread-safe: queue an event (kind, values...) for pump() in the Tk main loop."""
        self.events.put(e)

    def pump(self):
        """Tk main loop, every 100 ms: apply all queued events from worker threads.

        Event kinds: log, status, operation, proximity, done (task finished; may start a queued
        follow-up such as the clock-sync offer or a chained start), clock_offer, chain, countdown(_close),
        survey, map_preview, error, saved, campus_position(_error).
        """
        try:
            while True:
                e = self.events.get_nowait()
                if e[0] == 'log':
                    self.log.insert('end', translate_existing(e[1], LANGUAGE))
                    self.log.see('end')
                    with self.logfile.open('a') as f:
                        f.write(e[1])
                elif e[0] == 'status':
                    self.status[e[1]].set(translate_existing(e[2], LANGUAGE))
                    if e[1] == 'connection' and e[2].startswith('●'):
                        self.monitor_enabled = True
                elif e[0] == 'operation':
                    self.operation.set(e[1])
                elif e[0] == 'proximity':
                    self.proximity_text.set(e[1])
                    self.proximity_label.configure(foreground=e[2])
                elif e[0] == 'done':
                    self.operation.set('')
                    self.busy = False
                    self.progress.stop()
                    # Follow-up actions start only after the previous task released busy.
                    if self.pending_offer:
                        offer, self.pending_offer = self.pending_offer, None
                        self.root.after(0, lambda o=offer: self.offer_clock_sync(*o))
                    if self.chain_next:
                        key, self.chain_next = self.chain_next, None
                        self.root.after(0, lambda k=key: self.start(k, clock_checked=True))
                elif e[0] == 'clock_offer':
                    self.pending_offer = e[1:]
                elif e[0] == 'chain':
                    self.chain_next = e[1]
                elif e[0] == 'countdown':
                    self.show_countdown(e[1], e[2])
                elif e[0] == 'countdown_close':
                    self.close_countdown()
                elif e[0] == 'survey':
                    messagebox.showinfo(tr('Felmérés (csak olvas, nem indít és nem állít le semmit)'), e[1])
                elif e[0] == 'map_preview':
                    self.show_map_preview(e[1], e[2])
                elif e[0] == 'error':
                    messagebox.showerror('TRON Control', translate_existing(e[1], LANGUAGE))
                elif e[0] == 'saved':
                    self.saved = e[1]
                    self.name.set(Path(e[1]).stem)
                elif e[0] == 'campus_position':
                    self.campus_position_pending = False
                    _, process, world, point = e
                    if process is self.sim_process:
                        self.campus_starts[world] = point
                        try:
                            self.persist()
                        except OSError as exc:
                            messagebox.showerror('Gazebo', str(exc))
                        else:
                            x, y = point
                            messagebox.showinfo(
                                'Gazebo',
                                f"{tr('A Campus Heart kezdőpontja mentve.')}\nX = {x:.2f} m, Y = {y:.2f} m",
                            )
                elif e[0] == 'campus_position_error':
                    self.campus_position_pending = False
                    messagebox.showerror('Gazebo', e[1])
        except queue.Empty:
            pass
        self.update_simulation_status()
        self.root.after(100, self.pump)

    def host(self):
        """The robot IP from the entry field, validated as IPv4 (raises ValueError otherwise)."""
        ip = str(ipaddress.IPv4Address(self.ip.get().strip()))
        return ip

    def persist(self):
        """Save the settings (IP, folders, RViz config, language, simulation paths) to ~/.config/tron-control."""
        CONFIG.parent.mkdir(parents=True, exist_ok=True)
        CONFIG.write_text(
            json.dumps(
                {
                    'ip': self.ip.get(),
                    'destination': self.destination.get(),
                    'rviz': self.rviz_config.get(),
                    'language': LANGUAGE,
                    'sim_workspace': self.sim_workspace.get(),
                    'sim_launch': self.sim_launch.get(),
                    'campus_starts': self.campus_starts,
                    'campus_world_choice': self.campus_world_choice.get(),
                }
            )
        )

    def ssh_args(self, ip, cmd, tty=False):
        """ssh command line for running `cmd` on the robot through a login bash.

        BatchMode: never ask for a password here (the key must be set up; "Set up SSH" does that).
        tty=True (-tt) is used for long-running processes so Ctrl+C can be sent through stdin.
        Keep-alives make a dead Wi-Fi link fail within ~15 s instead of hanging.
        """
        return [
            'ssh',
            '-i',
            str(Path.home() / '.ssh/tron_control_ed25519'),
            '-tt' if tty else '-T',
            '-o',
            'BatchMode=yes',
            '-o',
            'ConnectTimeout=7',
            '-o',
            'ServerAliveInterval=5',
            '-o',
            'ServerAliveCountMax=3',
            'guest@' + ip,
            'bash -lc ' + shlex.quote(cmd),
        ]

    def remote(self, ip, cmd, timeout=20):
        """Run a short command on the robot and return its stdout; raise RuntimeError on failure."""
        r = subprocess.run(
            self.ssh_args(ip, cmd), stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=timeout
        )
        if r.returncode:
            raise RuntimeError(r.stderr.strip() or r.stdout.strip() or tr('SSH-parancs sikertelen'))
        return r.stdout.strip()

    def task(self, fn):
        """Run fn(ip) in a worker thread, one task at a time, with the progress bar running.
        An exception is logged and shown as an error dialog; "done" is always emitted at the end.
        """
        if self.busy:
            messagebox.showinfo(tr('Folyamatban'), tr('Várd meg az aktuális művelet végét.'))
            return
        try:
            ip = self.host()
            self.persist()
            self.terminal_language = LANGUAGE
        except ValueError:
            messagebox.showerror(tr('IP-cím'), tr('Érvényes IPv4-címet adj meg.'))
            return
        self.busy = True
        self.operation.set(tr('Folyamatban'))
        self.progress.start()

        def run():
            """Worker thread body."""
            try:
                fn(ip)
            except Exception as ex:
                self.emit('log', tr('HIBA: ') + str(ex) + '\n')
                self.emit('error', str(ex))
            finally:
                self.emit('done')

        threading.Thread(target=run, daemon=True).start()

    def setup_ssh(self):
        """Open a terminal with setup_ssh.sh: creates the key and copies it to the robot (password typed there)."""
        try:
            ip = self.host()
            self.persist()
            script = Path(__file__).with_name('setup_ssh.sh')
            subprocess.Popen(['gnome-terminal', '--', 'bash', str(script), ip, LANGUAGE])
        except Exception as ex:
            messagebox.showerror('SSH', str(ex))

    def open_process_terminal(self, key):
        """Open a read-only terminal that follows the log file of a process (tail -F)."""
        path = self.process_logs.get(key)
        if not path:
            messagebox.showinfo(
                'TRON Control',
                tr('Ehhez a folyamathoz még nincs saját napló. Ha külső terminálban fut, ott követhető.'),
            )
            return
        try:
            title = {
                'core': 'TRON • ROS master',
                'lidar': 'TRON • Livox LiDAR',
                'mapping': 'TRON • FAST-LIO',
                'bag': 'TRON1 • ROS bag',
                'simulation': 'TRON1 • Gazebo',
            }.get(key, 'TRON • ' + key)
            subprocess.Popen(
                ['gnome-terminal', '--window', '--title=' + title, '--', 'tail', '-n', '+1', '-F', str(path)]
            )
        except OSError as ex:
            self.emit('log', tr('Naplóterminál nem nyitható meg: ') + str(ex) + '\n')

    def enable_monitor(self):
        """Live proximity tab button: start the 5 s health monitor."""
        self.host()
        self.monitor_enabled = True

    def stop_all(self):
        """ "Stop all and save": first save any running recording (mapping, raw bag), then stop the
        LiDAR, the ROS master started here, and the local simulation.

        Fails closed: if a recording state is unclear, or something was started outside this
        window, nothing is stopped (so no data is lost).
        """
        if self.busy:
            messagebox.showinfo('TRON Control', tr('Várd meg az aktuális művelet végét.'))
            return

        def work(ip):
            """Worker thread: save recordings, check for external recorders, then stop sensors and master."""
            self.monitor_enabled = False
            # Fail closed: never stop sensors/master if saving could not finish.
            for key, pending, finish in [
                ('mapping', self.pending, self.finish_mapping),
                ('bag', self.bag_pending, self.finish_bag),
            ]:
                p = self.processes.get(key)
                if p and p.poll() is None and not pending:
                    raise RuntimeError('Unknown recording state: preserve processes and inspect logs.')
                if pending:
                    self.emit('operation', tr('… leállítás / írás') + ': ' + key)
                    finish(ip)
            # Externally started recorders cannot be finalized by this instance.
            for node in ['/laserMapping', '/tron_control_recorder']:
                try:
                    alive = self.node(ip, node)
                except Exception:
                    # 1.6.8: a second "stop all" after everything had stopped reported this as an error
                    # (2026-12-18). If the master is down and no ROS process runs, there is nothing to stop.
                    if self.robot_ros_stopped(ip):
                        self.stop_simulation()
                        self.emit(
                            'log',
                            'A roboton már minden le van állítva (nincs ROS központ és ROS folyamat). / '
                            'Everything on the robot is already stopped (no ROS master, no ROS process).\n',
                        )
                        return
                    raise RuntimeError('Cannot verify robot state; sensors/master were not stopped.')
                if alive:
                    raise RuntimeError('External recording still active: ' + node)
            self.emit('operation', 'LiDAR / ROS / Gazebo leállítása / stopping')
            if self.node(ip, '/livox_lidar_publisher2'):
                self.expected_stops.add('lidar')
                self.remote(ip, environment(ip) + 'rosnode kill /livox_lidar_publisher2', timeout=20)
                for _ in range(20):
                    if not self.node(ip, '/livox_lidar_publisher2'):
                        break
                    time.sleep(0.5)
                else:
                    raise RuntimeError('LiDAR shutdown could not be confirmed')
            for key in ['lidar', 'core']:
                p = self.processes.get(key)
                if p and p.poll() is None:
                    self.expected_stops.add(key)
                    p.stdin.write(b'\x03')
                    p.stdin.flush()
                    p.wait(timeout=30)
                self.emit(
                    'status',
                    key,
                    tr('○ szándékosan leállítva') if p or key == 'lidar' else tr('— nincs ellenőrizve'),
                )
            self.stop_simulation()
            if self.sim_process:
                self.sim_process.wait(timeout=30)
            self.emit(
                'log',
                'Leállítás kész. A mentett fájlok megmaradtak. A külső ROS központot nem állítottam le. / Stopped; saved files preserved; external ROS master untouched.\n',
            )

        self.task(work)

    def stop_lidar(self):
        """Stop the LiDAR driver node (refused while mapping or raw recording runs)."""

        def work(ip):
            """Worker thread: kill the known LiDAR node and wait until it is really gone."""
            for name in ['/laserMapping', '/tron_control_recorder']:
                if self.node(ip, name):
                    raise RuntimeError(tr('Előbb állítsd le a térképezést és a nyers rögzítést.'))
            self.expected_stops.add('lidar')
            self.emit('status', 'lidar', tr('… leállítás'))
            # Target only the known LiDAR ROS node, including an externally started instance.
            self.remote(ip, environment(ip) + 'rosnode kill /livox_lidar_publisher2', timeout=20)
            for _ in range(10):
                if not self.node(ip, '/livox_lidar_publisher2'):
                    self.emit('status', 'lidar', tr('○ szándékosan leállítva'))
                    return
                time.sleep(0.5)
            raise RuntimeError(tr('A LiDAR leállása nem igazolható.'))

        self.task(work)

    def monitor_tick(self):
        """Every 5 s (once enabled): ask the robot for message counts, running nodes and the nearest
        LiDAR point (LIVE_HEALTH), and update the status lines and the proximity tab.
        Runs in its own thread and never overlaps a task or another tick.
        """
        self.root.after(5000, self.monitor_tick)
        if not self.monitor_enabled or self.busy or self.monitor_busy:
            return
        try:
            ip = self.host()
        except ValueError:
            return
        self.monitor_busy = True

        def work():
            """Background thread: one health query and the resulting status events."""
            try:
                health = json.loads(self.remote(ip, environment(ip) + pycmd(LIVE_HEALTH), timeout=15))
                self.emit('status', 'connection', tr('● SSH elérhető'))
                self.emit('status', 'core', tr('● ROS központ elérhető'))
                counts = health['counts']
                for key, topic, node in [
                    ('lidar', 'lidar', '/livox_lidar_publisher2'),
                    ('mapping', 'cloud', '/laserMapping'),
                ]:
                    fresh = counts[topic] > 0 and (key != 'lidar' or counts['imu'] > 0)
                    alive = node in health['nodes']
                    if fresh and alive:
                        self.seen_live.add(key)
                        text = tr('● friss adat érkezik')
                    elif key in self.expected_stops:
                        text = tr('○ szándékosan leállítva')
                    elif alive or key in self.seen_live:
                        text = tr('! nincs friss adat / leállt')
                    else:
                        text = tr('○ nem fut')
                    self.emit('status', key, text)
                bag_alive = '/tron_control_recorder' in health['nodes']
                if bag_alive:
                    self.seen_live.add('bag')
                bag_text = (
                    tr('● node válaszol')
                    if bag_alive
                    else (
                        tr('! nincs friss adat / leállt')
                        if 'bag' in self.seen_live and 'bag' not in self.expected_stops
                        else tr('○ nem fut')
                    )
                )
                self.emit('status', 'bag', bag_text)
                distance = health['nearest']
                if not counts['lidar'] or distance is None:
                    self.emit('proximity', tr('! Nincs érvényes LiDAR-mérés'), '#c62828')
                else:
                    # Neutral text is deliberately never a green permission to move.
                    self.emit(
                        'proximity',
                        tr('Legközelebbi mért felület: %.2f m (szenzorközépponttól)') % distance,
                        '#946200' if distance < 1.5 else '#333333',
                    )
            except Exception:
                for key in ['connection', 'core', 'lidar', 'mapping', 'bag']:
                    self.emit('status', key, tr('! ellenőrzés sikertelen / állapot ismeretlen'))
                self.emit('proximity', tr('! Nincs érvényes LiDAR-mérés'), '#c62828')
            finally:
                self.monitor_busy = False

        threading.Thread(target=work, daemon=True).start()

    def sync_clock(self, then=None):
        """Set the robot clock from the Dell (the robot boots at 1970). clock_sync.py runs in a terminal
        because sudo on the robot needs the password typed by a person. Afterwards the offset is
        measured again; `then` = a step to start next (e.g. the LiDAR).
        """

        def work(ip):
            """Worker thread: refuse while sensors run, run clock_sync.py, verify the new offset."""
            for key in ['lidar', 'mapping', 'bag']:
                process = self.processes.get(key)
                if process is not None and process.poll() is None:
                    raise RuntimeError(tr('Előbb állítsd le a LiDAR-t, térképezést és nyers rögzítést.'))
            script = Path(__file__).with_name('clock_sync.py')
            self.emit(
                'operation',
                'Óraszinkron: a terminálban add meg a jelszót, majd a végén nyomj Entert. / Clock sync: enter password, then press Enter to close.',
            )
            subprocess.run(
                [
                    'gnome-terminal',
                    '--wait',
                    '--window',
                    '--title=TRON clock sync',
                    '--',
                    'python3',
                    str(script),
                    ip,
                ],
                check=True,
            )
            offset, uncertainty, _ = self.robot_clock(ip)
            if not clock_ok(offset, uncertainty):
                raise RuntimeError(tr('Az órák egyezése nem igazolható; próbáld újra.'))
            self.emit('log', tr('Óra ellenőrizve. A LiDAR újraindítható.\n'))
            self.emit('status', 'lidar', tr('— nincs ellenőrizve'))
            if then:
                self.emit('log', tr('LiDAR indítása szinkronizálás után.\n'))
                self.emit('chain', then)

        self.task(work)

    def robot_clock(self, ip):
        """(offset s, uncertainty s, robot time text) measured over SSH."""
        before = time.time()
        epoch = float(self.remote(ip, 'date +%s.%N').strip())
        after = time.time()
        offset, uncertainty = clock_offset(epoch, before, after)
        return offset, uncertainty, time.strftime('%Y-%m-%d %H:%M:%S', time.localtime(epoch))

    def offer_clock_sync(self, robot_text, offset):
        """Dialog when the robot clock is off: sync now (then start the LiDAR), start anyway, or cancel."""
        message = (
            tr('A robot órája: ')
            + robot_text
            + '\n'
            + tr('Eltérés a Dell órájától: ')
            + format_offset(offset)
            + '\n\n'
            + tr('A FAST-LIO és a felvételek időbélyegei így hibásak lesznek; a térképezés nem is indulna.')
            + '\n\n'
            + tr(
                'Igen: óra szinkronizálása most (a jelszót a megnyíló terminál kéri), utána a LiDAR magától indul.\nNem: LiDAR indítása így is.\nMégse: semmi nem indul.'
            )
        )
        answer = messagebox.askyesnocancel(tr('Robotóra'), message, icon='warning')
        if answer is True:
            self.sync_clock(then='lidar')
        elif answer is False:
            self.start('lidar', clock_checked=True)

    def survey(self):
        """ "Survey": run robot_probe.py (read-only) and show which ROS topics / TF the robot offers."""

        def work(ip):
            """Worker thread: run the probe, read its JSON summary line, show it."""
            script = Path(__file__).with_name('robot_probe.py')
            folder = Path(self.destination.get()).expanduser() / 'robot_probe'
            self.emit('operation', tr('Felmérés fut (kb. 30–60 mp)…'))
            r = subprocess.run(
                ['python3', str(script), '--ip', ip, '--outdir', str(folder), '--summary-json'],
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=300,
            )
            last = [line for line in r.stdout.splitlines() if line.startswith('{')]
            if not last:
                raise RuntimeError(
                    tr('A felmérés nem adott eredményt: ') + (r.stderr.strip()[-600:] or str(r.returncode))
                )
            data = json.loads(last[-1])
            text = survey_text(data['items']) + '\n\n' + tr('Teljes jelentés: ') + data['report']
            self.emit('log', '⌕ ' + text + '\n')
            self.emit('survey', text)

        self.task(work)

    def make_2d_map(self):
        """ "2D map from PCD": run map_from_pcd.py on the chosen PCD file(s) in a thread and show a preview.
        Uses its own thread (can take minutes) but still sets busy, like task().
        """
        if self.busy:
            messagebox.showinfo(tr('Folyamatban'), tr('Várd meg az aktuális művelet végét.'))
            return
        paths = filedialog.askopenfilenames(initialdir=self.destination.get(), filetypes=[('PCD', '*.pcd')])
        if not paths:
            return
        self.busy = True
        self.operation.set(tr('2D térkép készül; nagy PCD-nél több perc…'))
        self.progress.start()
        script = Path(__file__).with_name('map_from_pcd.py')

        def run():
            """Background thread: run the converter; the last stdout line is JSON with the output paths."""
            try:
                r = subprocess.run(
                    ['python3', str(script)] + list(paths),
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                    timeout=3600,
                )
                if r.returncode:
                    raise RuntimeError(r.stderr.strip()[-800:] or 'map_from_pcd failed')
                lines = r.stdout.strip().splitlines()
                result = json.loads(lines[-1])
                text = '\n'.join(lines[:-1])
                self.emit('log', text + '\n' + result['yaml'] + '\n')
                self.emit('map_preview', result['pgm'], text)
            except Exception as ex:
                self.emit('log', tr('HIBA: ') + str(ex) + '\n')
                self.emit('error', str(ex))
            finally:
                self.emit('done')

        threading.Thread(target=run, daemon=True).start()

    def show_map_preview(self, pgm, text):
        """Window with the new map image (scaled down to <= 800 px) and the converter's report."""
        window = tk.Toplevel(self.root)
        window.title(tr('Térkép-előnézet') + ' • ' + Path(pgm).name)
        try:
            image = tk.PhotoImage(master=window, file=pgm)
            factor = max(1, -(-max(image.width(), image.height()) // 800))
            if factor > 1:
                image = image.subsample(factor)
            self.map_preview_image = image
            tk.Label(window, image=image, bg='#888888').pack(padx=8, pady=8)
        except tk.TclError as ex:
            ttk.Label(window, text=str(ex)).pack(padx=8, pady=8)
        ttk.Label(
            window,
            text=tr(
                'fekete: akadály • fehér: mért padló • szürke: ismeretlen • (0,0) = a térképezés kezdőpontja'
            ),
        ).pack(padx=8)
        ttk.Label(window, text=text, font=('DejaVu Sans Mono', 9), justify='left').pack(
            padx=8, pady=8, anchor='w'
        )

    def show_countdown(self, text, cancellable):
        """Show / update the "stand still" countdown window (Cancel only while it can still be cancelled)."""
        if self.countdown_window is None or not self.countdown_window.winfo_exists():
            window = tk.Toplevel(self.root)
            window.title(tr('Állj meg a kezdőponton'))
            window.transient(self.root)
            window.protocol('WM_DELETE_WINDOW', self.countdown_cancel.set)
            self.countdown_text = tk.StringVar()
            ttk.Label(
                window,
                textvariable=self.countdown_text,
                font=('DejaVu Sans', 20, 'bold'),
                foreground='#173b66',
                justify='center',
            ).pack(padx=30, pady=24)
            self.countdown_button = ttk.Button(window, text=tr('Mégse'), command=self.countdown_cancel.set)
            self.countdown_button.pack(pady=(0, 16))
            self.countdown_window = window
        self.countdown_text.set(text)
        self.countdown_button.configure(state='normal' if cancellable else 'disabled')

    def close_countdown(self):
        """Close the countdown window if it is open."""
        if self.countdown_window is not None and self.countdown_window.winfo_exists():
            self.countdown_window.destroy()
        self.countdown_window = None

    def hold_still(self, seconds=STILL_SECONDS):
        """Countdown before FAST-LIO; raises if the operator cancels. No robot command is sent."""
        self.countdown_cancel.clear()
        for remaining in range(seconds, 0, -1):
            self.emit(
                'countdown',
                tr('A robot álljon mozdulatlanul a kezdőponton.\nFAST-LIO indul: %d mp') % remaining,
                True,
            )
            if self.countdown_cancel.wait(1):
                raise RuntimeError(tr('Térképezés megszakítva; semmi nem indult.'))
        self.emit('countdown', tr('FAST-LIO indul. Maradj mozdulatlanul…'), False)

    def robot_terminal(self):
        """Open an interactive ssh shell on the robot with the ROS environment loaded."""
        try:
            ip = self.host()
            # Interactive SSH: if the dedicated key is not set up, SSH asks for
            # the password in this terminal, never in a stored GUI text field.
            args = self.ssh_args(ip, environment(ip) + 'exec bash -i', tty=True)
            args = ['BatchMode=no' if value == 'BatchMode=yes' else value for value in args]
            subprocess.Popen(['gnome-terminal', '--window', '--title=TRON • SSH', '--'] + args)
            self.emit(
                'log', tr('Robot terminál: a kézi parancsok nem kerülnek az alkalmazás folyamatkezelésébe.\n')
            )
        except Exception as ex:
            messagebox.showerror('SSH', str(ex))

    def node(self, ip, name):
        """Does ROS node `name` answer a ping on the robot?"""
        script = (
            "import rosnode;print('YES' if rosnode.rosnode_ping(%r,max_count=1,verbose=False) else 'NO')"
            % name
        )
        return self.remote(ip, environment(ip) + pycmd(script), timeout=15).splitlines()[-1] == 'YES'

    def robot_ros_stopped(self, ip):
        """True only if the robot's ROS master is down AND no ROS / LiDAR / mapping process runs there."""
        try:
            self.master(ip)
            return False  # master answers: the normal checks apply
        except Exception:
            pass
        try:
            out = self.remote(
                ip, "pgrep -f '[r]osmaster|[r]oslaunch|[l]aserMapping|[l]ivox|[t]ron_control_recorder|[r]osbag' || echo NONE", timeout=10
            )
        except Exception:
            return False  # cannot tell: fail closed
        return out.strip().splitlines()[-1:] == ['NONE']

    def master(self, ip):
        """Is the robot's ROS master reachable? Raises if not (used as a check)."""
        script = (
            "import xmlrpc.client; r=xmlrpc.client.ServerProxy('http://%s:11311').getUri('/tron_control'); assert r[0]==1; print(r[2])"
            % ip
        )
        self.remote(ip, pycmd(script), timeout=10)

    def check(self):
        """① Check connection: ssh works, the ROS workspace exists, and log the robot clock."""

        def work(ip):
            """Worker thread."""
            self.emit('status', 'connection', tr('… ellenőrzés'))
            out = self.remote(ip, 'date -Iseconds; test -f ' + shlex.quote(SETUP) + ' && echo WORKSPACE_OK')
            if 'WORKSPACE_OK' not in out:
                raise RuntimeError(tr('A ROS workspace nem található.'))
            self.emit('log', tr('Robot elérhető. Robotóra: ') + out.splitlines()[0] + '\n')
            self.emit('status', 'connection', tr('● SSH elérhető'))

        self.task(work)

    def refresh(self):
        """ "Refresh status": check ssh, master, the three nodes and whether the main topics publish."""

        def work(ip):
            """Worker thread."""
            self.remote(ip, 'true')
            self.emit('status', 'connection', tr('● SSH elérhető'))
            try:
                self.master(ip)
                self.emit('status', 'core', tr('● ROS központ elérhető'))
            except Exception:
                self.emit('status', 'core', tr('○ nem elérhető'))
                return
            for key, name in [
                ('lidar', '/livox_lidar_publisher2'),
                ('mapping', '/laserMapping'),
                ('bag', '/tron_control_recorder'),
            ]:
                alive = self.node(ip, name)
                self.emit('status', key, tr('● node válaszol') if alive else tr('○ nem fut'))
            for topic in ['/livox/lidar', '/livox/imu', '/cloud_registered']:
                try:
                    self.remote(
                        ip,
                        environment(ip) + 'timeout 5s rostopic echo -n 1 --noarr ' + topic + ' >/dev/null',
                        timeout=12,
                    )
                    self.emit('log', topic + tr(': üzenet érkezik.\n'))
                except Exception:
                    self.emit('log', topic + tr(': 5 másodperc alatt nincs üzenet.\n'))

        self.task(work)

    def start(self, key, clock_checked=False):
        """② / ③ / ④: start the ROS master, the LiDAR driver or FAST-LIO mapping on the robot.

        Before starting: skip if already running (also when started outside this window); for the
        LiDAR check the robot clock (offer a sync if it is off); for mapping check clock, disk,
        memory, sim time and fresh LiDAR data, count down while the robot stands still, and prepare
        a new recording folder. After starting: wait up to 20 s until the node really answers.
        """
        if key in self.processes and self.processes[key].poll() is None:
            return
        filename = self.name.get().strip()
        if key == 'mapping' and (not re.fullmatch('[A-Za-z0-9][A-Za-z0-9_-]{0,79}', filename)):
            messagebox.showerror(
                tr('Térképnév'), tr('Angol betűk, számok, kötőjel és aláhúzás; legfeljebb 80 karakter.')
            )
            return

        def work(ip):
            """Worker thread: pre-checks, start the process over ssh, confirm that it runs."""
            self.remote(ip, 'true')
            self.emit('status', 'connection', tr('● SSH elérhető'))
            if key != 'core':
                self.master(ip)
            if key == 'core':
                try:
                    self.master(ip)
                    self.emit('status', 'core', tr('● már fut'))
                    return
                except Exception:
                    pass
            else:
                target = '/livox_lidar_publisher2' if key == 'lidar' else '/laserMapping'
                if self.node(ip, target):
                    self.emit('status', key, tr('● már fut (külső)'))
                    return
            # LiDAR: the robot clock must be right first (FAST-LIO rejects old time stamps).
            if key == 'lidar' and not clock_checked:
                offset, uncertainty, robot_text = self.robot_clock(ip)
                if not clock_ok(offset, uncertainty):
                    self.emit('status', 'lidar', tr('! robotóra eltér') + ' (' + format_offset(offset) + ')')
                    self.emit(
                        'log',
                        tr('A robot órája: ')
                        + robot_text
                        + '; '
                        + tr('Eltérés a Dell órájától: ')
                        + format_offset(offset)
                        + '\n',
                    )
                    self.emit('clock_offer', robot_text, offset)
                    return
                self.emit('log', tr('Robotóra rendben (eltérés: %.1f s).\n') % offset)
            # Mapping pre-checks: clock, disk / memory, real (not simulated) time, LiDAR data,
            # no unsaved earlier recording. Then a countdown while the robot stands still.
            if key == 'mapping':
                before = time.time()
                health = json.loads(self.remote(ip, pycmd(PREFLIGHT, ROOT)))
                if abs(health['epoch'] - (before + time.time()) / 2) > 5:
                    raise RuntimeError(tr('A robot és a laptop órája több mint 5 másodperccel eltér.'))
                if health['disk_free_GiB'] < 5 or health['memory_available_GiB'] < 2:
                    raise RuntimeError(
                        tr('Kevés szabad tárhely vagy memória. Futtasd az indulási ellenőrzést.')
                    )
                self.remote(
                    ip,
                    environment(ip)
                    + pycmd(
                        "import rospy; assert not rospy.get_param('/use_sim_time',False), 'Robot ROS uses simulated time'"
                    ),
                )
                if not self.node(ip, '/livox_lidar_publisher2'):
                    raise RuntimeError(tr('Előbb indítsd el a LiDAR-t.'))
                for topic in ['/livox/lidar', '/livox/imu']:
                    self.remote(
                        ip,
                        environment(ip) + 'timeout 5s rostopic echo -n 1 --noarr ' + topic + ' >/dev/null',
                        timeout=12,
                    )
                if self.pending:
                    raise RuntimeError(tr('Előbb fejezd be az előző felvétel mentését.'))
                self.hold_still()
                dest = ROOT + '/PCD/' + filename
                launch = self.remote(ip, pycmd(PREPARE_CHUNKS, ROOT, dest)).strip()
                self.pending = (ip, dest)
                self.saved = None
            # Start the process over ssh with a TTY (Ctrl+C through stdin stops it cleanly later).
            cmd = {
                'core': 'exec roscore',
                'lidar': 'exec roslaunch livox_ros_driver2 msg_MID360.launch',
                'mapping': 'exec roslaunch ' + shlex.quote(launch) if key == 'mapping' else '',
            }[key]
            self.expected_stops.discard(key)
            p = subprocess.Popen(
                self.ssh_args(ip, environment(ip) + cmd, tty=True),
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                bufsize=0,
            )
            self.processes[key] = p
            logfile = self.log_dir / (key + '_' + time.strftime('%Y%m%d_%H%M%S') + '.log')
            logfile.write_text(
                tr('NAPLÓABLAK — csak megfigyelés. A leállítást és mentést a vezérlőablakban végezd.\n')
            )
            self.process_logs[key] = logfile
            self.open_process_terminal(key)
            self.emit('status', key, tr('… indul'))
            threading.Thread(target=self.read_process, args=(key, p), daemon=True).start()
            # Confirm: up to 20 s for the master / node to answer.
            for _ in range(20):
                if p.poll() is not None:
                    raise RuntimeError(tr('A folyamat kilépett; részletek a naplóban.'))
                try:
                    if key == 'core':
                        self.master(ip)
                        alive = True
                    else:
                        alive = self.node(
                            ip, '/livox_lidar_publisher2' if key == 'lidar' else '/laserMapping'
                        )
                    if alive:
                        self.emit('status', key, tr('● működik (itt indult)'))
                        if key == 'mapping':
                            self.emit(
                                'countdown',
                                tr('FAST-LIO fut. Még néhány másodpercig maradj mozdulatlanul…'),
                                False,
                            )
                            time.sleep(STILL_AFTER)
                            self.emit('log', tr('Mehet: a térképezés fut. Lassan, egyenletesen haladj.\n'))
                        return
                except Exception:
                    pass
                time.sleep(1)
            raise RuntimeError(tr('Az indulás még nincs igazolva. Használd az Állapot frissítése gombot.'))

        def guarded(ip):
            """Always close the countdown window, even if starting failed."""
            try:
                work(ip)
            finally:
                if key == 'mapping':
                    self.emit('countdown_close')

        self.task(guarded)

    def read_process(self, key, p):
        """Reader thread: copy a process's output to its log file and the main log; report its exit code."""
        while True:
            chunk = p.stdout.read(2048)
            if not chunk:
                break
            text = chunk.decode('utf-8', 'replace')
            with self.process_logs[key].open('a') as output:
                output.write(text)
            self.emit('log', '[' + key + '] ' + text)
        rc = p.wait()
        with self.process_logs[key].open('a') as output:
            output.write('\n' + tr('Folyamat kilépési kódja: ') + str(rc) + '\n')
        expected = key in self.expected_stops
        self.emit('status', key, ('○ ' if expected else '! ') + tr('leállt (%s)') % rc)

    def stop_mapping(self):
        """⑥ Stop and save: only for mapping started from this window."""
        p = self.processes.get('mapping')
        if not p or not self.pending:
            messagebox.showinfo(
                tr('Térképezés'),
                tr(
                    'Csak az ebből az ablakból indított térképezést tudom leállítani. A korábbi mentés másolásához használd a 7. gombot.'
                ),
            )
            return
        ip, dest = self.pending

        self.task(self.finish_mapping)

    def finish_mapping(self, _):
        """Stop FAST-LIO with Ctrl+C (it writes the PCD when it stops), wait up to 5 min, then move and
        check the saved PCD part(s) on the robot (FINALIZE_CHUNKS). Never forces a kill.
        """
        p = self.processes['mapping']
        ip, dest = self.pending
        self.emit('status', 'save', tr('… leállítás / írás'))
        if p.poll() is None:
            self.expected_stops.add('mapping')
            p.stdin.write(b'\x03')
            p.stdin.flush()
        try:
            p.wait(timeout=300)
        except subprocess.TimeoutExpired:
            raise RuntimeError(
                tr(
                    'A leállítás még tart. Nem küldtem kényszerleállítást. Nézd meg a naplót; ne zárd be az ablakot.'
                )
            )
        if p.returncode != 0:
            raise RuntimeError(
                tr('Az SSH/roslaunch hibával lépett ki; a scans.pcd-t külön ellenőrizni kell.')
            )
        details = self.remote(ip, pycmd(FINALIZE_CHUNKS, ROOT, dest, VALIDATE), timeout=300)
        self.emit('saved', dest)
        self.pending = None
        self.emit('status', 'save', tr('● méret ellenőrizve'))
        self.emit('log', tr('Mentve saját néven: ') + dest + tr('\nPCD-ellenőrzés: ') + details + '\n')

    def copy_map(self, chosen_override=None, kind="pcd"):
        """⑦ Copy a recording (PCD map or raw bag folder) from the robot to the Dell, verified.

        Every file goes to a temporary .part file with scp, then size and SHA-256 are compared with
        the robot's copy before it gets its real name. A recording folder is assembled in a hidden
        temp folder and appears under its final name only when complete.
        """
        name = self.name.get().strip()
        chosen = chosen_override or self.saved
        if not chosen:
            name = tk.simpledialog.askstring(
                tr('Meglévő térkép'),
                tr('Roboton lévő felvételmappa vagy régi fájl neve (.pcd nélkül):'),
                initialvalue='Jenna_test_map',
                parent=self.root,
            )
            if name is None:
                return
            if not re.fullmatch('[A-Za-z0-9][A-Za-z0-9_-]{0,79}', name):
                messagebox.showerror(tr('Név'), tr('Csak angol betű, szám, kötőjel és aláhúzás.'))
                return
            chosen = ROOT + '/PCD/' + name
        folder = Path(self.destination.get()).expanduser()

        def work(ip):
            """Worker thread: list the files, copy and verify each, then publish the result."""
            # A recording folder, or a legacy single .pcd file with the same name.
            resolved = self.remote(
                ip, pycmd("import os,sys; p=sys.argv[1]; print(p if os.path.exists(p) else p+'.pcd')", chosen)
            ).strip()
            if kind == 'bag':
                entries = json.loads(
                    self.remote(ip, environment(ip) + pycmd(VALIDATE_BAGS, resolved), timeout=300)
                )['files']
            else:
                entries = json.loads(self.remote(ip, pycmd(LIST_RECORDING, resolved, VALIDATE), timeout=300))
            folder.mkdir(parents=True, exist_ok=True)
            is_recording = not resolved.endswith('.pcd')
            final = folder / Path(resolved).name
            if final.exists():
                raise RuntimeError(tr('Már létezik a célfájl: ') + str(final))
            import tempfile, shutil

            # Recording folders are assembled in a hidden temp folder first.
            output = Path(tempfile.mkdtemp(prefix='.tron-copy-', dir=str(folder))) if is_recording else folder
            try:
                for meta in entries:
                    chosen_file = meta['path']
                    dest = output / Path(chosen_file).name
                    if dest.exists():
                        raise RuntimeError(tr('Már létezik a célfájl: ') + str(dest))
                    import tempfile

                    fd, tmp = tempfile.mkstemp(prefix=dest.name + '.', suffix='.part', dir=str(output))
                    os.close(fd)
                    tmp = Path(tmp)
                    self.emit('status', 'copy', tr('… másolás; várj'))
                    self.emit(
                        'log',
                        tr('Másolás indul: %.2f GB. Maradj a robot Wi-Fi-jén.\n')
                        % (meta['bytes'] / 1000000000.0),
                    )
                    try:
                        result = subprocess.run(
                            [
                                'scp',
                                '-i',
                                str(Path.home() / '.ssh/tron_control_ed25519'),
                                '-o',
                                'BatchMode=yes',
                                '-o',
                                'ConnectTimeout=7',
                                '-o',
                                'ServerAliveInterval=5',
                                '-o',
                                'ServerAliveCountMax=3',
                                'guest@' + ip + ':' + chosen_file,
                                str(tmp),
                            ],
                            capture_output=True,
                            text=True,
                        )
                        if result.returncode:
                            raise RuntimeError(result.stderr or tr('Másolási hiba'))
                        if tmp.stat().st_size != meta['bytes']:
                            raise RuntimeError(tr('Eltérő fájlméret'))
                        self.emit('status', 'copy', tr('… SHA-256 ellenőrzés'))
                        remote_hash = self.remote(
                            ip, 'sha256sum ' + shlex.quote(chosen_file), timeout=300
                        ).split()[0]
                        digest = hashlib.sha256()
                        with tmp.open('rb') as f:
                            for block in iter(lambda: f.read(1024 * 1024), b''):
                                digest.update(block)
                        if digest.hexdigest() != remote_hash:
                            raise RuntimeError(tr('Eltérő SHA-256 ellenőrzőösszeg'))
                        # Verified: give the file its real name (a hard link, so it appears complete or not at all).
                        os.link(str(tmp), str(dest))
                        tmp.unlink()
                        self.emit('log', tr('Kész, azonos SHA-256: ') + str(dest) + '\n')
                    finally:
                        if tmp.exists():
                            tmp.unlink()
                if is_recording:
                    (output / 'manifest.json').write_text(
                        json.dumps(
                            {
                                'format': 'tron-bag-1' if kind == 'bag' else 'tron-recording-1',
                                'files': entries,
                            },
                            indent=2,
                        )
                    )
                    # mkdir reserves the public name; partial transfers never appear complete.
                    final.mkdir()
                    try:
                        for item in output.iterdir():
                            os.link(str(item), str(final / item.name))
                    except Exception:
                        shutil.rmtree(final)
                        raise
                self.emit('status', 'copy', tr('● másolat ellenőrizve'))
            finally:
                if is_recording:
                    shutil.rmtree(output)

        self.task(work)

    def preflight(self):
        """ "Preflight check": clock difference, free disk / memory, ROS master and LiDAR topics."""

        def work(ip):
            """Worker thread."""
            before = time.time()
            data = json.loads(self.remote(ip, pycmd(PREFLIGHT, ROOT)))
            data['clock_difference_seconds'] = round(data['epoch'] - (before + time.time()) / 2, 2)
            self.emit('log', tr('Indulási ellenőrzés: ') + json.dumps(data, indent=2) + '\n')
            self.master(ip)
            for topic in ['/livox/lidar', '/livox/imu']:
                try:
                    self.remote(
                        ip,
                        environment(ip) + 'timeout 5s rostopic echo -n 1 --noarr ' + topic + ' >/dev/null',
                        timeout=12,
                    )
                    self.emit('log', topic + tr(': üzenet érkezik.\n'))
                except Exception:
                    self.emit('log', topic + tr(': 5 másodperc alatt nincs üzenet.\n'))
            if abs(data['clock_difference_seconds']) > 5:
                raise RuntimeError(tr('A robot és a laptop órája több mint 5 másodperccel eltér.'))
            self.emit(
                'log', tr('Az óra és az erőforrásadatok ellenőrizve. A részleteket nézd meg a naplóban.\n')
            )

        self.task(work)

    def open_pcd(self):
        """Open saved PCD file(s) in pcl_viewer."""
        import shutil
        from local_tools import viewer_command

        paths = filedialog.askopenfilenames(initialdir=self.destination.get(), filetypes=[('PCD', '*.pcd')])
        if not paths:
            return
        if not shutil.which('pcl_viewer'):
            messagebox.showinfo(
                'PCL Viewer', tr('A pontfelhőnéző hiányzik. A Dell termináljában: sudo apt install pcl-tools')
            )
            return
        try:
            subprocess.Popen(viewer_command(paths))
        except Exception as ex:
            messagebox.showerror('PCL Viewer', str(ex))

    def find_sim_launch(self):
        """Find installed Gazebo launch files in the workspace and let the user pick one by number."""
        from local_tools import gazebo_launch_candidates
        from tkinter import simpledialog

        candidates = gazebo_launch_candidates(self.sim_workspace.get())
        if not candidates:
            messagebox.showinfo(
                'Gazebo', tr('Nem találtam Gazebo launch fájlt. Ellenőrizd a workspace útvonalát.')
            )
            return
        root = Path(self.sim_workspace.get()).expanduser().resolve()
        labels = ['%d. %s' % (i + 1, str(Path(p).relative_to(root))) for i, p in enumerate(candidates)]
        selection = simpledialog.askinteger(
            'Gazebo',
            tr('Válaszd ki a TRON1 indítójának sorszámát:') + '\n\n' + '\n'.join(labels),
            minvalue=1,
            maxvalue=len(candidates),
            parent=self.root,
        )
        if selection:
            self.sim_launch.set(candidates[selection - 1])
            self.persist()

    def pick_sim_launch(self):
        """Pick a Gazebo launch file with a file dialog."""
        path = filedialog.askopenfilename(
            initialdir=str(Path(self.sim_workspace.get()).expanduser() / 'src'),
            filetypes=[('Gazebo launch', '*.launch')],
        )
        if path:
            self.sim_launch.set(path)
            self.persist()

    def training_world(self):
        """Start the obstacle test world (training.world) without a robot."""
        self.sim_world.set(str(Path(__file__).with_name('training.world')))
        self.start_simulation(False)

    def pick_world(self):
        """Pick a Gazebo world file."""
        path = filedialog.askopenfilename(filetypes=[('Gazebo world', '*.world')])
        if path:
            self.sim_world.set(path)

    def start_simulation(self, robot=False, *, wheelfoot=False, campus_heart=False, navigation=False):
        """Start a local Gazebo simulation (own ROS master, 11321) in its own process group.

        Variants: an empty / chosen world, a TRON1 launch file, WF_TRON1B, or Campus Heart (optionally
        with A→B navigation and the saved start position). Commands come from local_tools.py.
        """
        from local_tools import (
            campus_heart_simulation_command,
            simulation_command,
            wheelfoot_simulation_command,
        )

        if self.sim_process and self.sim_process.poll() is None:
            messagebox.showinfo('Gazebo', tr('A szimuláció már fut.'))
            return
        try:
            world_key = None
            if self.sim_launch_dir is not None:
                self.sim_launch_dir.cleanup()
                self.sim_launch_dir = None
            if campus_heart:
                world = self.campus_world_path()
                if world is None:
                    return
                if not world.is_file() and self.campus_world_choice.get() == 'v3':
                    raise ValueError(tr('A Campus Heart V3 világ hiányzik:') + f' {world}')
                if not world.is_file():
                    selected = filedialog.askopenfilename(
                        title='Campus Heart', filetypes=[('Gazebo world', '*.world')]
                    )
                    if not selected:
                        return
                    world = Path(selected)
                self.sim_launch_dir = tempfile.TemporaryDirectory(prefix='tron-campus-')
                world_key = str(world.resolve())
                cmd = campus_heart_simulation_command(
                    self.sim_workspace.get(),
                    world,
                    self.sim_launch_dir.name,
                    start=self.campus_starts.get(world_key),
                    navigation=navigation,
                )
            elif wheelfoot:
                cmd = wheelfoot_simulation_command(self.sim_workspace.get())
            else:
                launch = self.sim_launch.get() if robot else ''
                if robot and not launch:
                    self.pick_sim_launch()
                    launch = self.sim_launch.get()
                if robot and not launch:
                    return
                cmd = simulation_command(
                    self.sim_workspace.get(), launch, self.sim_world.get() if not robot else ''
                )
            logfile = self.log_dir / ('simulation_' + time.strftime('%Y%m%d_%H%M%S') + '.log')
            import os

            with logfile.open('wb') as output:
                self.sim_process = subprocess.Popen(
                    ['bash', '-c', cmd], stdout=output, stderr=subprocess.STDOUT, start_new_session=True
                )
            self.campus_world = world_key
            self.campus_navigation = navigation
            self.process_logs['simulation'] = logfile
            self.open_process_terminal('simulation')
            self.emit(
                'log', tr('Szimuláció indítása kérve; külön helyi ROS: 11321. Ellenőrizd a Gazebo ablakát.\n')
            )
        except Exception as ex:
            messagebox.showerror('Gazebo', str(ex))

    def campus_world_path(self):
        """The .world file of the chosen Campus Heart world (V3 ships with the app, the old one is on the Dell)."""
        if self.campus_world_choice.get() == 'v3':
            from local_tools import CAMPUS_V3_WORLD

            return Path(__file__).resolve().parent / 'sim/campus_v3/world' / CAMPUS_V3_WORLD
        return Path.home() / 'Documents/Tron/CampusHeart_3D_with_walls' / 'CampusHeart_centered_green.world'

    def campus_world_changed(self):
        """World switch: put the walker route of that world into the form and remember the choice."""
        from local_tools import WALKER_DEFAULT, WALKER_DEFAULT_V3

        route = WALKER_DEFAULT_V3 if self.campus_world_choice.get() == 'v3' else WALKER_DEFAULT
        for field, value in zip(self.walker_fields, route):
            field.set('%g' % value)
        self.persist()

    def save_campus_start(self):
        """Save the robot's current Gazebo position as the Campus Heart start (read in a thread)."""
        from local_tools import read_campus_robot_position

        process, world = self.sim_process, self.campus_world
        if process is None or world is None or process.poll() is not None or process is self.sim_stop_process:
            messagebox.showinfo('Gazebo', tr('Előbb indítsd el a Campus Heart szimulációt.'))
            return
        if self.campus_position_pending:
            return
        self.campus_position_pending = True

        def capture():
            """Background thread: read the position from Gazebo and report it as an event."""
            try:
                point = read_campus_robot_position()
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                self.emit(
                    'campus_position_error',
                    tr('Nem sikerült beolvasni a robot helyét a Gazebóból.') + '\n' + str(exc),
                )
            else:
                self.emit('campus_position', process, world, point)

        threading.Thread(target=capture, daemon=True).start()

    def cancel_campus_navigation(self):
        """Cancel the Campus Heart navigation goal in the simulation."""
        from local_tools import cancel_campus_navigation

        process = self.sim_process
        if process is None or process.poll() is not None or process is self.sim_stop_process:
            messagebox.showinfo('Gazebo', tr('A navigáció nem fut.'))
            return

        def send():
            """Background thread: send the cancel and log the result."""
            try:
                sent = cancel_campus_navigation()
            except (OSError, subprocess.SubprocessError) as exc:
                self.emit('error', tr('Nem sikerült megállítani a navigációt.') + '\n' + str(exc))
            else:
                self.emit(
                    'log',
                    (
                        tr('A navigáció megállítva: a robot lassít és áll.\n')
                        if sent
                        else tr('A navigáció nem fut.') + '\n'
                    ),
                )

        threading.Thread(target=send, daemon=True).start()

    def walker_simulation_ready(self):
        """The walking person needs a running Campus Heart simulation with navigation."""
        process = self.sim_process
        if (
            process is None
            or process.poll() is not None
            or process is self.sim_stop_process
            or not self.campus_navigation
        ):
            messagebox.showinfo('Gazebo', tr('Előbb indítsd el az A→B navigációt.'))
            return False
        return True

    def run_walker(self, arguments, mode):
        """Start walker.py with the given arguments in its own process group; mode = "walk" or "park"."""
        from local_tools import walker_command

        script = Path(__file__).resolve().with_name('walker.py')
        self.walker_log = self.log_dir / ('walker_' + time.strftime('%Y%m%d_%H%M%S') + '.log')
        with self.walker_log.open('wb') as output:
            self.walker_process = subprocess.Popen(
                ['bash', '-c', walker_command(script, arguments)],
                stdout=output,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        self.walker_mode = mode

    def start_walker(self):
        """Start the walking person on the route typed in the fields (validated by local_tools)."""
        from local_tools import walker_arguments

        if not self.walker_simulation_ready():
            return
        if self.walker_process is not None and self.walker_process.poll() is None:
            messagebox.showinfo('Gazebo', tr('A sétáló ember már fut. Új útvonalhoz előbb állítsd meg.'))
            return
        try:
            arguments = walker_arguments([f.get() for f in self.walker_fields])
        except ValueError as exc:
            messagebox.showerror('Gazebo', tr(str(exc)))
            return
        self.run_walker(arguments, 'walk')
        self.emit('log', tr('Sétáló ember indítva.') + ' ' + ' '.join(arguments) + '\n')

    def stop_walker(self):
        """Ctrl+C: the person stops where it is and stays an obstacle the robot sees."""
        import signal

        process = self.walker_process
        if process is None or process.poll() is not None:
            return
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            pass

    def remove_walker(self):
        """Moves the person out of the world. It is never deleted: Gazebo 11 can abort on a delete."""
        if not self.walker_simulation_ready():
            return
        process = self.walker_process
        if process is not None and process.poll() is None:
            if self.walker_mode == 'park':
                return
            self.stop_walker()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                messagebox.showerror('Gazebo', tr('A sétáló ember nem állt meg. Próbáld újra.'))
                return
        self.run_walker(['--park'], 'park')
        self.emit('log', tr('Sétáló ember eltüntetése kérve.') + '\n')

    def walker_message(self):
        """Last meaningful line of the walker's own output."""
        try:
            lines = [
                line
                for line in self.walker_log.read_text(errors='replace').splitlines()
                if line.strip() and 'WARN' not in line
            ]
        except (OSError, AttributeError):
            return ''
        return lines[-1].strip() if lines else ''

    def stop_simulation(self):
        """Stop the simulation (Ctrl+C to its whole process group); the status shows "stopping" until it exits."""
        import signal

        self.stop_walker()
        with self.sim_stop_lock:
            process = self.sim_process
            if process is None or process is self.sim_stop_process or process.poll() is not None:
                return
            self.sim_stop_process = process
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                return
            except OSError as exc:
                self.sim_stop_process = None
                self.emit('error', tr('Nem sikerült leállítani a szimulációt.') + '\n' + str(exc))
                return
        self.emit('log', tr('Szimuláció leállítása kérve.\n'))

    def update_simulation_status(self):
        """Called by pump() every 100 ms: simulation and walker status texts, stop button and progress bar."""
        process = self.sim_process
        exit_code = process.poll() if process is not None else None
        running = process is not None and exit_code is None
        stop_requested = process is not None and process is self.sim_stop_process
        stopping = running and stop_requested
        if stopping:
            status = 'Gazebo leállítása…'
        elif running:
            status = 'A szimuláció fut.'
        elif process is None:
            status = 'A szimuláció áll.'
        elif exit_code == 0 or stop_requested:
            status = 'A szimuláció leállt.'
        else:
            status = 'A szimuláció hibával leállt. Nézd meg a naplót.'
        translated_status = tr(status)
        if self.sim_status.get() != translated_status:
            self.sim_status.set(translated_status)
            self.sim_stop_button.state(['!disabled'] if running and not stopping else ['disabled'])
        walker = self.walker_process
        if walker is None:
            walker_text = ''
        elif walker.poll() is None:
            walker_text = tr('● sétál') if self.walker_mode == 'walk' else tr('… eltüntetés')
            if not running or stop_requested:
                self.stop_walker()
        elif walker.returncode == 0:
            walker_text = (
                tr('■ megállt, akadályként ott áll') if self.walker_mode == 'walk' else tr('○ eltüntetve')
            )
        else:
            walker_text = tr('! hibával leállt: ') + self.walker_message()
        if self.walker_status.get() != walker_text:
            self.walker_status.set(walker_text)
        if stopping and not self.sim_stop_progress.winfo_manager():
            self.sim_stop_progress.pack(side='left')
            self.sim_stop_progress.start()
        elif not stopping and self.sim_stop_progress.winfo_manager():
            self.sim_stop_progress.stop()
            self.sim_stop_progress.pack_forget()

    def start_bag(self):
        """ "Start raw recording": rosbag of LiDAR + IMU (+ TF, Odometry) on the robot, 1 GiB parts.
        Checks clock, disk space, an already running recorder and fresh LiDAR data first.
        """
        if self.processes.get('bag') and self.processes['bag'].poll() is None:
            return
        name = self.name.get().strip()
        if not re.fullmatch('[A-Za-z0-9][A-Za-z0-9_-]{0,79}', name):
            messagebox.showerror('ROS bag', tr('Csak angol betű, szám, kötőjel és aláhúzás.'))
            return

        def work(ip):
            """Worker thread: checks, create the folder, start rosbag, confirm that the recorder node runs."""
            if self.bag_pending:
                raise RuntimeError(tr('Előbb zárd le az előző nyers felvételt.'))
            self.master(ip)
            before = time.time()
            health = json.loads(self.remote(ip, pycmd(PREFLIGHT, ROOT)))
            if abs(health['epoch'] - (before + time.time()) / 2) > 5:
                raise RuntimeError(tr('A robot és a laptop órája több mint 5 másodperccel eltér.'))
            if health['disk_free_GiB'] < 5:
                raise RuntimeError(tr('Kevés szabad tárhely vagy memória. Futtasd az indulási ellenőrzést.'))
            if self.node(ip, '/tron_control_recorder'):
                raise RuntimeError(tr('Már fut nyers adatrögzítő.'))
            for topic in ['/livox/lidar', '/livox/imu']:
                self.remote(
                    ip,
                    environment(ip) + 'timeout 5s rostopic echo -n 1 --noarr ' + topic + ' >/dev/null',
                    timeout=12,
                )
            dest = ROOT + '/bags/' + name + '_' + time.strftime('%Y%m%d_%H%M%S')
            self.remote(
                ip,
                pycmd(
                    "import os,sys; os.makedirs(os.path.dirname(sys.argv[1]),exist_ok=True);os.mkdir(sys.argv[1])",
                    dest,
                ),
            )
            self.bag_pending = (ip, dest)
            self.bag_saved = None
            cmd = (
                'exec rosbag record --split --size=1024 --buffsize=256 --min-space=5G -O '
                + shlex.quote(dest + '/raw.bag')
                + ' /livox/lidar /livox/imu /tf /tf_static /Odometry __name:=tron_control_recorder'
            )
            p = subprocess.Popen(
                self.ssh_args(ip, environment(ip) + cmd, tty=True),
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                bufsize=0,
            )
            self.processes['bag'] = p
            logfile = self.log_dir / ('bag_' + time.strftime('%Y%m%d_%H%M%S') + '.log')
            logfile.touch()
            self.process_logs['bag'] = logfile
            self.open_process_terminal('bag')
            threading.Thread(target=self.read_process, args=('bag', p), daemon=True).start()
            for _ in range(15):
                if p.poll() is not None:
                    raise RuntimeError(tr('A folyamat kilépett; részletek a naplóban.'))
                if self.node(ip, '/tron_control_recorder'):
                    self.emit('status', 'bag', tr('● node válaszol'))
                    return
                time.sleep(1)
            raise RuntimeError(tr('Az indulás még nincs igazolva. Használd az Állapot frissítése gombot.'))

        self.task(work)

    def stop_bag(self):
        """ "Stop raw recording"."""
        p = self.processes.get('bag')
        if not p or not self.bag_pending:
            return
        ip, dest = self.bag_pending
        self.task(self.finish_bag)

    def finish_bag(self, _):
        """Stop rosbag with Ctrl+C and validate the closed bag files (VALIDATE_BAGS)."""
        p = self.processes['bag']
        ip, dest = self.bag_pending
        self.expected_stops.add('bag')
        if p.poll() is None:
            p.stdin.write(b'\x03')
            p.stdin.flush()
        p.wait(timeout=120)
        if p.returncode != 0:
            raise RuntimeError(tr('A nyers rögzítő hibával lépett ki; őrizd meg a fájlokat.'))
        info = self.remote(ip, environment(ip) + pycmd(VALIDATE_BAGS, dest), timeout=300)
        self.bag_saved = dest
        self.bag_pending = None
        self.emit('status', 'bag', tr('● méret ellenőrizve'))
        self.emit('log', tr('Nyers felvétel lezárva: ') + dest + '\n' + info + '\n')

    def copy_bag(self):
        """ "Copy raw recording": the last one, or a folder name typed by the user; verified like ⑦."""
        chosen = self.bag_saved
        if not chosen:
            name = tk.simpledialog.askstring(
                'ROS bag', tr('A roboton lévő nyers felvételmappa neve:'), parent=self.root
            )
            if not name:
                return
            if not re.fullmatch('[A-Za-z0-9][A-Za-z0-9_-]{0,119}', name):
                return
            chosen = ROOT + '/bags/' + name
        self.copy_map(chosen_override=chosen, kind='bag')

    def choose_folder(self):
        """Pick the copy destination folder."""
        folder = filedialog.askdirectory()
        if folder:
            self.destination.set(folder)

    def choose_rviz(self):
        """Pick a saved RViz configuration for ⑤."""
        path = filedialog.askopenfilename(filetypes=[(tr('RViz beállítás'), '*.rviz')])
        if path:
            self.rviz_config.set(path)
            self.persist()

    def open_folder(self):
        """Open the map folder in the file manager."""
        folder = Path(self.destination.get()).expanduser()
        folder.mkdir(parents=True, exist_ok=True)
        subprocess.Popen(['xdg-open', str(folder)])

    def reset_rviz(self):
        """Forget the chosen RViz configuration: ⑤ uses the built-in live mapping view again."""
        self.rviz_config.set('')
        self.persist()
        self.emit('log', tr('A következő RViz indítás a TRON1 élő pontfelhőnézetét használja.\n'))

    def rviz(self):
        """⑤ Open RViz on the Dell for live mapping, after checking that a fresh mapped cloud arrives."""
        custom = self.rviz_config.get().strip()

        def work(ip):
            """Worker thread: probe /cloud_registered, prepare the config, start RViz in a terminal."""
            self.master(ip)
            # Verify a new mapped message before opening a mapping-specific view.
            probe = "import rospy,json;from sensor_msgs.msg import PointCloud2;rospy.init_node('tron_rviz_check',anonymous=True,disable_signals=True);m=rospy.wait_for_message('/cloud_registered',PointCloud2,timeout=6);print(json.dumps({'frame':m.header.frame_id}))"
            try:
                frame = json.loads(self.remote(ip, environment(ip) + pycmd(probe), timeout=15))['frame']
            except Exception:
                raise RuntimeError(
                    tr(
                        'Nincs friss térképpontfelhő. Ellenőrizd a kapcsolatot, majd indítsd el a LiDAR-t és a térképezést.'
                    )
                )
            if not frame:
                raise RuntimeError('Point cloud frame_id is empty')
            if custom:
                config = Path(custom).expanduser()
                if not config.is_file():
                    raise RuntimeError('Selected RViz configuration does not exist: ' + str(config))
            else:
                template = Path(__file__).with_name('live_mapping.rviz').read_text()
                config = self.log_dir / 'live_mapping.rviz'
                config.write_text(template.replace('__FRAME__', json.dumps(frame)))
            out = subprocess.check_output(['ip', '-j', 'route', 'get', ip], text=True)
            laptop = json.loads(out)[0]['prefsrc']
            ipaddress.IPv4Address(laptop)
            cmd = (
                'source /opt/ros/noetic/setup.bash && export ROS_MASTER_URI='
                + shlex.quote('http://' + ip + ':11311')
                + ' ROS_IP='
                + shlex.quote(laptop)
                + ' && unset ROS_HOSTNAME && exec '
                + shlex.join(['rviz', '-d', str(config)])
            )
            subprocess.Popen(['gnome-terminal', '--window', '--title=TRON1 RViz', '--', 'bash', '-lc', cmd])
            self.emit('status', 'rviz', tr('↗ megnyitás kérve'))
            self.emit('log', 'RViz: ' + str(config) + '; /cloud_registered; frame=' + frame + '\n')

        self.task(work)

    def close(self):
        """Window close: ask once, then stop what this app started and exit (never hangs)."""
        if getattr(self, 'closing', False):
            return
        recording = [
            k for k in ('mapping', 'bag') if self.processes.get(k) and self.processes[k].poll() is None
        ]
        running = (
            self.nav.anything_running()
            or any(p.poll() is None for p in self.processes.values())
            or (self.sim_process is not None and self.sim_process.poll() is None)
            or (self.walker_process is not None and self.walker_process.poll() is None)
        )
        action = close_action(running, recording, self.busy)
        if action == 'refuse':
            messagebox.showwarning(
                tr('Még futnak folyamatok'),
                tr('Térképezés vagy felvétel fut. Előbb mentsd (⑥ Leállítás és mentés), különben elveszik.'),
            )
            return
        if action == 'ask' and not messagebox.askyesno(
            tr('Kilépés'),
            tr(
                'Leállítsam a navigációt és minden itt indított folyamatot, és kilépjek?\n\nA LimX vezérlőhöz nem nyúlok. A robotot a távirányítóval ültesd le.'
            ),
        ):
            return
        self.closing = True
        self.persist()
        if action == 'quit':
            self.root.destroy()
            return
        self.emit('log', tr('Kilépés: a folyamatok leállítása…\n'))
        try:
            self.root.title(self.root.title() + ' — ' + tr('leállítás…'))
        except tk.TclError:
            pass

        def work():
            """Background thread: stop navigation first, then LiDAR / master, then everything else."""
            try:
                self.nav.shutdown()
                for key in ('lidar', 'core'):
                    p = self.processes.get(key)
                    if p and p.poll() is None:
                        self.expected_stops.add(key)
                        try:
                            p.stdin.write(b'\x03')
                            p.stdin.flush()
                            p.wait(timeout=15)
                        except (OSError, subprocess.TimeoutExpired):
                            p.terminate()
                for p in list(self.processes.values()) + [self.sim_process, self.walker_process]:
                    if p is not None and p.poll() is None:
                        p.terminate()
            finally:
                self.root.after(0, self.root.destroy)

        threading.Thread(target=work, daemon=True).start()
        # Hard deadline: the window goes away even if the robot or the network does not answer.
        self.root.after(60000, self.root.destroy)

    def shutdown_dialog(self):
        """ "End session": stop the LiDAR and ROS master started here (not while recording)."""
        if self.busy:
            return
        if any(self.processes.get(k) and self.processes[k].poll() is None for k in ['mapping', 'bag']):
            return
        if not messagebox.askyesno(
            tr('Munkamenet vége'),
            tr('Leállítsam az itt indított LiDAR-t és ROS központot? A külső folyamatokhoz nem nyúlok.'),
        ):
            return

        def work(ip):
            """Worker thread."""
            for key in ['lidar', 'core']:
                p = self.processes.get(key)
                if p and p.poll() is None:
                    self.expected_stops.add(key)
                    p.stdin.write(b'\x03')
                    p.stdin.flush()
                    p.wait(timeout=30)
            self.emit('log', tr('Az itt indított folyamatok leálltak. Most bezárhatod az ablakot.\n'))

        self.task(work)


if __name__ == '__main__':
    import tkinter.simpledialog

    # className must match StartupWMClass in install.sh (taskbar icon grouping).

    root = tk.Tk(className='TronControl171')
    icon_path = Path(__file__).with_name('tron-control-icon.png')
    if icon_path.is_file():
        icon = tk.PhotoImage(master=root, file=str(icon_path))
        root.iconphoto(True, icon)
    App(root)
    root.mainloop()
