"""TRON Control • Navigation tab (A→B) — real robot or local 2D simulator, standard library only.

Everything the demo needs without Claude:
  place (Labor / Campus) → update robot → start navigation → RViz (A = 2D Pose Estimate,
  B = 2D Nav Goal) → enable motion (safe bridge) → STOP / end.
Safety stays in the robot-side code: bridge (30 Hz, 0.3 s watchdog, WALK-only, max 0.3 m/s,
localization gate, geofence), tron_guard (stops before obstacles), virtual walls (nav map).
This tab only starts / stops those programs and shows what they report.

How the tab talks to the robot:
  * ssh (through the main app: app.ssh_args / app.remote) starts tron_nav and the bridge on the robot,
  * tron_nav/tools/nav_status.py runs on the Dell, connected to the robot's ROS master, and
    reports JSON lines on stdout (localization, goal, guard, live pipeline state); commands
    (cancel, init, global, mode) go to its stdin,
  * the bridge's log file is read once a second for fence / drift / foreign motion / battery events.

File layout:
  1. texts: TEXTS_EN (Hungarian -> English) and tr()
  2. places (tron_nav/places/*/place.yaml) and the shell commands built from them
  3. "What is happening now?" panel: live_lines()
  4. pop-up notices (robot-vacuum style): NOTICES, notice(), bridge_notice(), guard_notice()
  5. black-box recording, simulator command, deploy archive, robot clean-up command
  6. button state styles
  7. NoticePopup (pop-up window) and NavPanel (the tab itself)
Pure functions (no Tk, no ROS) are unit-tested in test_nav.py / test_16x.py.
"""

import json
import os
from pathlib import Path
import shlex
import signal
import subprocess
import tarfile
import io
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

# ---------------------------------------------------------------------------------------------------
# Paths and constants
# ---------------------------------------------------------------------------------------------------
APP_DIR = Path(__file__).resolve().parent
NAV_DIR = APP_DIR / 'tron_nav'
BRIDGE_DIR = APP_DIR / 'bridge'
# Where ① puts tron_nav on the robot (the bridge goes to ~/tron_bridge).
ROBOT_NAV = '~/tron_ws/tron_nav'
# Own ROS master port for the Navigation tab simulator (the sim tests use 11313).
SIM_MASTER_PORT = 11323
# Files copied from bridge/ to the robot by ①.
BRIDGE_FILES = ('tron_cmd_bridge.py', 'test_bridge.py', 'livox_live_view.py', 'live_view.rviz')

# ---------------------------------------------------------------------------------------------------
# 1. Texts. The UI is written in Hungarian; this table gives the English version of every text.
#    Every new UI text must be added here too (project rule since 1.6.4).
# ---------------------------------------------------------------------------------------------------
TEXTS_EN = {
    'Navigáció • A→B': 'Navigation • A→B',
    'NAVIGÁCIÓ • A ponttól B pontig': 'NAVIGATION • from A to B',
    'Helyszín:': 'Place:',
    'Üzemmód:': 'Mode:',
    'Valódi robot': 'Real robot',
    'Szimuláció (Dell, robot nélkül)': 'Simulation (Dell, no robot)',
    '①  Navigáció frissítése a roboton': '①  Update navigation on the robot',
    'A Dellen lévő navigációs kódot és hidat felmásolja a robotra, és lefuttatja a híd tesztjeit.': 'Copies the navigation code and bridge to the robot and runs the bridge tests.',
    '②  Navigáció indítása': '②  Start navigation',
    'Valódi robot: előtte a Robot fülön ② ROS központ és ③ LiDAR. A robot ettől még nem mozdul.': 'Real robot: first start ② ROS master and ③ LiDAR on the Robot tab. The robot does not move yet.',
    '③  RViz megnyitása': '③  Open RViz',
    '2D Pose Estimate = A pont (ahol a robot áll), 2D Nav Goal = B pont.': '2D Pose Estimate = point A (where the robot stands), 2D Nav Goal = point B.',
    '⌂  Kezdőpont (ahol a térképezés indult)': '⌂  Start point (where mapping started)',
    'Mi történik most?': 'What is happening now?',
    'Részletes napló': 'Detailed log',
    'Odometria': 'Odometry',
    'Akadály-scan': 'Obstacle scan',
    'Lokalizáció': 'Localization',
    'Útvonaltervezés': 'Path planning',
    'Haladás': 'Driving',
    'Mozgás-híd': 'Motion bridge',
    'FAST-LIO (LiDAR+IMU)': 'FAST-LIO (LiDAR+IMU)',
    'szintezett LiDAR-szelet': 'levelled LiDAR slice',
    'likelihood-field illesztés': 'likelihood-field matching',
    'move_base • GlobalPlanner': 'move_base • GlobalPlanner',
    'DWA helyi tervező': 'DWA local planner',
    'tron_guard': 'tron_guard',
    'WebSocket → LimX': 'WebSocket → LimX',
    'fut, friss adat': 'running, fresh data',
    'nincs friss adat (%.0f s)': 'no fresh data (%.0f s)',
    'követés': 'tracking',
    'nincs cél': 'no goal',
    'út %.1f m': 'path %.1f m',
    'nincs útvonal': 'no path',
    'áll': 'standing',
    'hátralévő %.1f m': 'remaining %.1f m',
    'szabad': 'clear',
    'vár': 'waiting',
    'engedélyezve, csak WALK + lokalizálva, 0,3 s watchdog': 'enabled, only WALK + localized, 0.3 s watchdog',
    'Csak ha a robot ott áll, ahol a térképezés indult, annak irányába nézve (±0,3 m, ±15° finomítás). Máshol: RViz 2D Pose Estimate.': 'Only if the robot stands where mapping started, facing that way (±0.3 m, ±15° refinement). Elsewhere: RViz 2D Pose Estimate.',
    'Ennek a helyszínnek nincs kezdőpontja (place.yaml: start).': 'This place has no start point (place.yaml: start).',
    'kezdőpont elküldve, illesztés…': 'start pose sent, matching…',
    'Kezdőpont: ': 'Start point: ',
    'nem illeszkedik – jó helyen áll a robot? Próbáld 2D Pose Estimate-tel': 'no match – is the robot on the mark? Try a 2D Pose Estimate',
    'a jó helyzet megmaradt': 'good pose kept',
    '④  Automatikus helymeghatározás': '④  Automatic localization',
    'Ha nem akarsz A pontot kattintani: a robot az egész térképen megkeresi magát. RViz-ben ellenőrizd!': 'If you do not want to click point A: the robot searches the whole map. Check it in RViz!',
    '⑤  Mozgás engedélyezése': '⑤  Enable motion',
    'Csak valódi robotnál. Elindítja a biztonságos hidat: max 0,3 m/s, kerítés, csak WALK módban és lokalizálva.': 'Real robot only. Starts the safe bridge: max 0.3 m/s, fence, only in WALK mode and localized.',
    '■  ÁLLJ': '■  STOP',
    'Cél törlése + mozgás tiltása. Végső vészfék: a távirányító (két kar benyomása).': 'Cancels the goal and disables motion. Final emergency stop: the remote (press both sticks).',
    '⑥  Navigáció leállítása': '⑥  Stop navigation',
    'Leállítja a hidat és a navigációt (a LiDAR fut tovább).': 'Stops the bridge and navigation (LiDAR keeps running).',
    'Helyzet:': 'Localization:',
    'Cél:': 'Goal:',
    'Mozgás:': 'Motion:',
    'Akadályfigyelő:': 'Obstacle guard:',
    'nem fut': 'not running',
    'tiltva': 'disabled',
    'ENGEDÉLYEZVE': 'ENABLED',
    'nincs': 'none',
    'lokalizálva': 'localized',
    'nincs lokalizálva': 'not localized',
    'Mozgás engedélyezése': 'Enable motion',
    'Biztonsági ellenőrzés — csak akkor igen, ha MINDEGYIK igaz:\n\n• A robot áll, WALK módban van (L1+△).\n• Valaki a távirányítónál van, és tudja a vészféket (két kar benyomása).\n• A robot körül és az útvonalon nincs ember.\n• RViz-ben a piros pontok a térkép falaira esnek (jó a helyzet).\n\nMehet a mozgás engedélyezése?': 'Safety check — answer yes only if ALL are true:\n\n• The robot stands in WALK mode (L1+△).\n• Someone holds the remote and knows the e-stop (press both sticks).\n• No people around the robot or on the path.\n• In RViz the red points fall on the map walls (pose is right).\n\nEnable motion?',
    'Előbb indítsd el a navigációt (②).': 'Start navigation first (②).',
    'A robot még nincs lokalizálva. Adj meg A pontot RViz-ben (2D Pose Estimate) vagy használd a ④ gombot.': 'The robot is not localized yet. Set point A in RViz (2D Pose Estimate) or use button ④.',
    'Ennek a helyszínnek a térképét nem a robot LiDAR-ja vette fel, ezért valódi robottal még nem használható. Előbb vegyél fel térképet a helyszínen.': "This place's map was not recorded by the robot's LiDAR, so it cannot be used with the real robot yet. Record a map at the place first.",
    'A navigáció már fut.': 'Navigation is already running.',
    'Nem fut a LiDAR a roboton. Robot fül: ② ROS központ, ③ LiDAR.': 'LiDAR is not running on the robot. Robot tab: ② ROS master, ③ LiDAR.',
    'A térképezés (FAST-LIO) fut. Előbb állítsd le (⑥ a Robot fülön), mert a navigáció saját FAST-LIO-t indít.': 'Mapping (FAST-LIO) is running. Stop it first (⑥ on the Robot tab); navigation starts its own FAST-LIO.',
    'Szimulációban nincs mozgásengedélyezés: a szimulált robot magától követi a parancsokat.': 'No motion enable in simulation: the simulated robot follows commands directly.',
    'ÁLLJ: cél törölve, mozgás tiltva.\n': 'STOP: goal cancelled, motion disabled.\n',
    'Navigációs napló': 'Navigation log',
    'Navigációs napló: ': 'Navigation log: ',
    '… folyamatban': '… in progress',
    'hiba – lásd a naplót': 'error – see the log',
    'Másolás a robotra: tron_nav + híd, utána a híd tesztjei…': 'Copying to the robot: tron_nav + bridge, then the bridge tests…',
    'kész, tesztek OK': 'done, tests OK',
    'indul (szimuláció)': 'starting (simulation)',
    'indul, várj ~20 s': 'starting, wait ~20 s',
    'LiDAR fut, térképezés nem fut. Navigáció indítása: ': 'LiDAR running, mapping not running. Starting navigation: ',
    'leállt (kód %s) – lásd a naplót': 'exited (code %s) – see the log',
    'fut': 'running',
    '60 s után sincs válasz – lásd a naplót': 'no answer after 60 s – see the log',
    'elvesztette a helyzetét': 'lost its position',
    'megnyitva': 'opened',
    'keresés az egész térképen': 'searching the whole map',
    'tiltva (ÁLLJ)': 'disabled (STOP)',
    'leállítva': 'stopped',
    'leállítás': 'stopping',
    'kész': 'done',
    'Cél: ': 'Goal: ',
    'több hasonló hely – 2D Pose Estimate kell': 'several look-alike places – give a 2D Pose Estimate',
    'több hasonló hely – Kezdőpont vagy 2D Pose Estimate kell': 'several look-alike places – use Start point or a 2D Pose Estimate',
    'fut (nincs akadály)': 'running (clear)',
    'nincs egyezés – pontosabb 2D Pose Estimate': 'no match – more precise 2D Pose Estimate',
    'nem találta – 2D Pose Estimate kell': 'not found – give a 2D Pose Estimate',
    'Roboton visszamaradt navigáció: ': 'Navigation left on the robot: ',
    'Roboton visszamaradt navigáció: nincs': 'Navigation left on the robot: none',
    'a robot ellenőrzése nem sikerült: ': 'could not check the robot: ',
    'kerítés: a robot túl messzire ment az indulási ponttól, mozgás lezárva. Új cél vagy ⑤ újra.': 'fence: the robot went too far from where it started, motion locked. New goal or ⑤ again.',
    'kerítés – lezárva': 'fence – locked',
    'A robot magától gurul (elmászott a nullpont): ÁLLJ, ültesd le, zero kalibráció, állítsd fel újra.': 'The robot rolls by itself (zero drifted): STOP, sit it down, zero calibration, stand it up again.',
    'gurul – kalibráld': 'rolling – recalibrate',
    'Rögzítés (rosbag, max 500 MB): ': 'Recording (rosbag, max 500 MB): ',
    'A robot gyorsabban mozog, mint amit a navigáció küld (távirányító vagy saját mozgás): cél törölve, mozgás lezárva. Új céllal folytatható.': 'The robot moves faster than navigation commands (remote control or by itself): goal cancelled, motion locked. A new goal continues.',
    'idegen mozgás – lezárva': 'foreign motion – locked',
    'kerítés: célonként, cél + %(margin)g m, max %(max)g m': 'fence: per goal, goal + %(margin)g m, max %(max)g m',
    'Akadályfigyelő: ': 'Obstacle guard: ',
    '① Frissítés': '① Update',
    '② Navigáció': '② Navigation',
    '③ RViz': '③ RViz',
    '④ Helymeghatározás': '④ Localization',
    '⑤ Mozgás': '⑤ Motion',
    '⑥ Leállítás': '⑥ Stop',
    '⌂ Kezdőpont': '⌂ Start point',
    # 1.6.4: Normál / Szűk mode and pop-ups
    'Célba ért': 'Goal reached',
    'A robot elérte a célt. Új célt az RViz-ben adhatsz (2D Nav Goal).': 'The robot reached the goal. Give a new goal in RViz (2D Nav Goal).',
    'Nem talál utat': 'No path found',
    'A robot nem talál utat a célig: a cél fal vagy bútor mellett, tiltott helyen vagy elzárt helyen van. Adj új célt a szabad (fehér) területen, legalább 0,5 m-re a falaktól. Szűk helyen kapcsolj Szűk módra.': 'The robot finds no path to the goal: the goal is next to a wall or furniture, in a forbidden area or closed off. Give a new goal in the free (white) area, at least 0.5 m from walls. In tight places switch to Tight mode.',
    'Elakadt': 'Stuck',
    'A robot %(s)d másodperce áll, mert valami túl közel van előtte. Nézd meg, mi van ott: tolj odébb egy széket, kapcsolj Szűk módra, vagy adj új célt.': 'The robot has been standing for %(s)d seconds because something is too close in front of it. Check what is there: move a chair away, switch to Tight mode, or give a new goal.',
    'Nem tud megfordulni': 'Cannot turn',
    'Valami túl közel van a robot oldalához vagy sarkához, ezért nem fordul. Ha mögötte szabad, magától hátrál egy kicsit. Ha nem, told el az akadályt, vagy adj új célt.': 'Something is too close to the side or a corner of the robot, so it does not turn. If the space behind it is free, it backs out a little by itself. If not, move the obstacle away or give a new goal.',
    'Hátrál': 'Backing out',
    'A robot se előre, se fordulni nem tudott, ezért lassan hátrál kb. 25 cm-t, és újratervez.': 'The robot could neither go forward nor turn, so it slowly backs out about 25 cm and plans again.',
    'Elvesztette a helyét': 'Position lost',
    'A robot nem tudja, hol van (piros LOST az RViz-ben), ezért nem mozog. RViz 2D Pose Estimate: kattints oda, ahol a robot áll, és húzd abba az irányba, amerre néz.': 'The robot does not know where it is (red LOST in RViz), so it does not move. RViz 2D Pose Estimate: click where the robot stands and drag in the direction it faces.',
    'Alacsony akku': 'Low battery',
    'Az akku %(p)d%%. Fejezd be a mostani célt, és cserélj akkut. 20%% alatt a robot magától leül, és megszakad a wifi.': 'Battery at %(p)d%%. Finish the current goal and change the battery. Below 20%% the robot sits down by itself and the wifi drops.',
    'Az akku majdnem lemerült': 'Battery almost empty',
    'Az akku %(p)d%%. Ültesd le a robotot most (L1+X), és cserélj akkut. Csere után a robot újraindul: Robot fül, óra szinkronizálása.': 'Battery at %(p)d%%. Sit the robot down now (L1+X) and change the battery. After the change the robot restarts: Robot tab, sync the clock.',
    'Idegen mozgás': 'Foreign motion',
    'A robot gyorsabban mozgott, mint amit a navigáció kér (távirányító vagy saját mozgás). A cél törölve, a mozgás lezárva. Új céllal folytathatod.': 'The robot moved faster than navigation asks (remote control or by itself). Goal cancelled, motion locked. Continue with a new goal.',
    'Magától gurul': 'Rolling by itself',
    'A robot gurul, pedig nem kap parancsot (elmászott a nullpont). ÁLLJ, ültesd le, zero kalibráció (L1+R1), állítsd fel újra.': 'The robot rolls without a command (zero drifted). STOP, sit it down, zero calibration (L1+R1), stand it up again.',
    'Kerítés': 'Fence',
    'A robot túl messzire ment attól a ponttól, ahol a célt kapta (kerítés), a mozgás lezárva. Adj közelebbi célt, vagy nyomd újra az ⑤-öt.': 'The robot went too far from where it got the goal (fence), motion locked. Give a closer goal or press ⑤ again.',
    'A mód nem váltott': 'Mode not changed',
    'A Normál/Szűk mód váltása nem sikerült: %(msg)s. Fut a navigáció (②)?': 'Switching Normal/Tight mode failed: %(msg)s. Is navigation (②) running?',
    'Navigációs mód:': 'Navigation mode:',
    'Normál (min. 10 cm hely)': 'Normal (min. 10 cm gap)',
    'Szűk (folyosó, szlalom: min. 8 cm hely, lassabb fordulás)': 'Tight (corridor, slalom: min. 8 cm gap, slower turning)',
    'Hangjelzés': 'Sound',
    'Normál': 'Normal',
    'Szűk': 'Tight',
    ' mód aktív': ' mode active',
    'Navigációs mód aktív: ': 'Navigation mode active: ',
    'Navigációs mód: ': 'Navigation mode: ',
    ' (min. 8 cm hely, lassabb fordulás)': ' (min. 8 cm gap, slower turning)',
    ' (min. 10 cm hely)': ' (min. 10 cm gap)',
    ' – a következő indításkor': ' – from the next start',
    'Értesítés: ': 'Notice: ',
}


def tr(text, language):
    """Translate a Hungarian UI text to English when language is "en"; unknown texts stay Hungarian."""
    return TEXTS_EN.get(text, text) if language == 'en' else text


# ---------------------------------------------------------------------------------------------------
# 2. Places and robot commands
# ---------------------------------------------------------------------------------------------------
def read_place(folder):
    """Minimal reader for place.yaml (flat key: value, lists in [..]); no PyYAML needed."""
    data = {'folder': str(folder), 'name': Path(folder).name}
    for line in (Path(folder) / 'place.yaml').read_text(encoding='utf-8').splitlines():
        # Drop comments; values are lists [..], true/false, numbers or plain text.
        line = line.split('#', 1)[0].strip()
        if ':' not in line:
            continue
        key, value = (s.strip() for s in line.split(':', 1))
        if value.startswith('['):
            data[key] = [float(v) for v in value.strip('[]').split(',') if v.strip()]
        elif value.lower() in ('true', 'false'):
            data[key] = value.lower() == 'true'
        else:
            try:
                data[key] = float(value)
            except ValueError:
                data[key] = value
    data['id'] = Path(folder).name
    return data


def list_places(nav_dir=NAV_DIR):
    """All places (folders with a place.yaml under tron_nav/places), "lab" first."""
    places = []
    root = Path(nav_dir) / 'places'
    if root.is_dir():
        # lab first: it is the default and the only place with a real-robot map so far
        for folder in sorted(root.iterdir(), key=lambda f: (f.name != 'lab', f.name)):
            if (folder / 'place.yaml').is_file():
                places.append(read_place(folder))
    return places


NAV_MODES = ('normal', 'tight')


def robot_nav_command(place_id, mode='normal'):
    """Shell command (run on the robot) that starts tron_nav for a place and mode."""
    cmd = 'bash ' + ROBOT_NAV + '/tools/start_nav.sh ' + shlex.quote('place:=' + place_id)
    if mode != 'normal':
        cmd += ' ' + shlex.quote('mode:=' + mode)
    return cmd


def robot_bridge_command(fence, fence_max=8.0, fence_margin=1.5):
    """Shell command (run on the robot) that starts the safe bridge with this fence (m).

    fence = radius before the first goal; every goal moves the centre to the robot with radius goal
    distance + fence_margin, at most fence_max (place.yaml; the bridge caps them at 40 m / 8 m).
    """
    return (
        'FENCE=' + shlex.quote('%g' % float(fence))
        + ' FENCE_MAX=' + shlex.quote('%g' % float(fence_max))
        + ' FENCE_MARGIN=' + shlex.quote('%g' % float(fence_margin))
        + ' bash ' + ROBOT_NAV + '/tools/start_bridge.sh'
    )


def start_pose_command(place):
    """nav_status.py command that puts the robot on the place's start mark (place.yaml: start)."""
    start = place.get('start')
    if not start or len(start) != 3:
        raise ValueError('place has no start pose')
    x, y, yaw = (float(v) for v in start)
    for v in (x, y, yaw):
        if v != v or v in (float('inf'), float('-inf')):
            raise ValueError('bad start pose')
    return 'init %.3f %.3f %.1f %.2f %.1f' % (x, y, yaw, START_SIGMA_XY, START_SIGMA_YAW)


# ---------------------------------------------------------------------------------------------------
# 3. "What is happening now?" panel: one row per pipeline stage (key, name, what it uses).
# ---------------------------------------------------------------------------------------------------
LIVE_STAGES = (
    ('odom', 'Odometria', 'FAST-LIO (LiDAR+IMU)'),
    ('scan', 'Akadály-scan', 'szintezett LiDAR-szelet'),
    ('loc', 'Lokalizáció', 'likelihood-field illesztés'),
    ('plan', 'Útvonaltervezés', 'move_base • GlobalPlanner'),
    ('drive', 'Haladás', 'DWA helyi tervező'),
    ('guard', 'Akadályfigyelő', 'tron_guard'),
    ('bridge', 'Mozgás-híd', 'WebSocket → LimX'),
)


def live_lines(live, loc, motion, t=lambda s: s):
    """Plain-language state of every stage: {key: (text, colour)}. live = nav_status 'live' JSON,
    loc = last 'loc' JSON, motion = text of the Motion status. Pure function (tested)."""
    # Colours: green, amber, red, grey.
    ok, warn, bad, idle = '#16803c', '#946200', '#c62828', '#666666'
    nodes = live.get('nodes')

    def running(key):
        """Is this stage's node running? Unknown node list (None) counts as running."""
        return nodes is None or key in nodes

    res = {}
    # Odometry and scan: running and fresh (< 2 s)?
    for key, node, age_key in (('odom', 'fastlio', 'odom_age'), ('scan', 'scan', 'scan_age')):
        age = live.get(age_key)
        if not running(node):
            res[key] = (t('nem fut'), bad)
        elif age is None or age > 2.0:
            res[key] = (t('nincs friss adat (%.0f s)') % (age or 0), warn)
        else:
            res[key] = (t('fut, friss adat'), ok)
    if not running('loc'):
        res['loc'] = (t('nem fut'), bad)
    elif loc.get('localized'):
        text = t('követés') + ' %.2f' % loc.get('score', 0.0)
        if loc.get('pose'):
            text += '  x=%.1f y=%.1f' % tuple(loc['pose'][:2])
        res['loc'] = (text, ok)
    else:
        res['loc'] = (t('nincs lokalizálva') + ' %.2f' % loc.get('score', 0.0), warn)
    # Planner: goal state and path length.
    status = live.get('goal_status', 'IDLE')
    if not running('planner'):
        res['plan'] = (t('nem fut'), bad)
    elif status in ('ACTIVE', 'PENDING'):
        plan = live.get('plan_len')
        res['plan'] = ((t('út %.1f m') % plan) if plan is not None else '…', ok)
    elif status == 'ABORTED':
        res['plan'] = ('ABORTED – ' + t('nincs útvonal'), bad)
    else:
        res['plan'] = (t('nincs cél') + ('' if status == 'IDLE' else ' (' + status + ')'), idle)
    # Driving: the command that really goes to the bridge, and the distance left.
    v, w = live.get('v', 0.0), live.get('w', 0.0)
    if abs(v) > 0.005 or abs(w) > 0.005:
        text = 'v=%.2f m/s  ω=%.2f rad/s' % (v, w)
        if live.get('remaining') is not None:
            text += '  ' + t('hátralévő %.1f m') % live['remaining']
        res['drive'] = (text, ok)
    else:
        res['drive'] = (t('áll'), idle)
    # Guard: clear, STOP (red) or another event (amber).
    guard = live.get('guard')
    if not running('guard'):
        res['guard'] = (t('nem fut'), bad)
    elif guard is None or guard == 'clear':
        res['guard'] = (t('szabad'), ok)
    else:
        res['guard'] = (guard, bad if guard.startswith('STOP') else warn)
    # Bridge: shown as enabled only if its node is really seen on the ROS master.
    if running('bridge') and nodes is not None and 'bridge' in nodes:
        res['bridge'] = (
            motion or t('engedélyezve, csak WALK + lokalizálva, 0,3 s watchdog'),
            ok if '!' not in (motion or '') else bad,
        )
    else:
        res['bridge'] = (t('tiltva'), idle)
    return res


# ---------------------------------------------------------------------------------------------------
# 4. Pop-up notices (Hungarian here; English in TEXTS_EN). %(name)s fields are filled by notice().
# ---------------------------------------------------------------------------------------------------
# 1.6.3: robot-vacuum style pop-ups. kind -> (level, title, text). level: info | warn | error.
NOTICES = {
    'reached': ('info', 'Célba ért', 'A robot elérte a célt. Új célt az RViz-ben adhatsz (2D Nav Goal).'),
    'no_path': (
        'error',
        'Nem talál utat',
        'A robot nem talál utat a célig: a cél fal vagy bútor mellett, tiltott helyen '
        'vagy elzárt helyen van. Adj új célt a szabad (fehér) területen, legalább 0,5 m-re a falaktól. '
        'Szűk helyen kapcsolj Szűk módra.',
    ),
    'stuck': (
        'warn',
        'Elakadt',
        'A robot %(s)d másodperce áll, mert valami túl közel van előtte. Nézd meg, mi van ott: '
        'tolj odébb egy széket, kapcsolj Szűk módra, vagy adj új célt.',
    ),
    'cant_turn': (
        'warn',
        'Nem tud megfordulni',
        'Valami túl közel van a robot oldalához vagy sarkához, ezért nem fordul. '
        'Ha mögötte szabad, magától hátrál egy kicsit. Ha nem, told el az akadályt, vagy adj új célt.',
    ),
    'backout': (
        'info',
        'Hátrál',
        'A robot se előre, se fordulni nem tudott, ezért lassan hátrál kb. 25 cm-t, és újratervez.',
    ),
    'lost': (
        'error',
        'Elvesztette a helyét',
        'A robot nem tudja, hol van (piros LOST az RViz-ben), ezért nem mozog. '
        'RViz 2D Pose Estimate: kattints oda, ahol a robot áll, és húzd abba az irányba, amerre néz.',
    ),
    'battery_low': (
        'warn',
        'Alacsony akku',
        'Az akku %(p)d%%. Fejezd be a mostani célt, és cserélj akkut. '
        '20%% alatt a robot magától leül, és megszakad a wifi.',
    ),
    'battery_critical': (
        'error',
        'Az akku majdnem lemerült',
        'Az akku %(p)d%%. Ültesd le a robotot most (L1+X), '
        'és cserélj akkut. Csere után a robot újraindul: Robot fül, óra szinkronizálása.',
    ),
    'foreign': (
        'error',
        'Idegen mozgás',
        'A robot gyorsabban mozgott, mint amit a navigáció kér (távirányító vagy saját '
        'mozgás). A cél törölve, a mozgás lezárva. Új céllal folytathatod.',
    ),
    'drift': (
        'warn',
        'Magától gurul',
        'A robot gurul, pedig nem kap parancsot (elmászott a nullpont). ÁLLJ, ültesd le, '
        'zero kalibráció (L1+R1), állítsd fel újra.',
    ),
    'fence': (
        'error',
        'Kerítés',
        'A robot túl messzire ment attól a ponttól, ahol a célt kapta (kerítés), a mozgás lezárva. Adj közelebbi célt, vagy nyomd újra az ⑤-öt.',
    ),
    'mode_fail': (
        'error',
        'A mód nem váltott',
        'A Normál/Szűk mód váltása nem sikerült: %(msg)s. Fut a navigáció (②)?',
    ),
}
# Pop-up header colour and freedesktop sound per level.
NOTICE_COLORS = {'info': '#1b7f3b', 'warn': '#b26a00', 'error': '#c62828'}
NOTICE_SOUNDS = {'info': 'complete.oga', 'warn': 'dialog-warning.oga', 'error': 'suspend-error.oga'}
SOUND_DIR = Path('/usr/share/sounds/freedesktop/stereo')
NOTICE_COOLDOWN = 30.0  # s: the same kind of pop-up at most this often (reached: every goal)
STUCK_AFTER = 8.0  # s of guard STOP while a goal is active -> "Elakadt"
CANT_TURN_AFTER = 5.0


def notice(kind, language='hu', **values):
    """(level, title, text) of a pop-up in `language`; values fill the %(..)s fields. Pure (tested)."""
    level, title, text = NOTICES[kind]
    title, text = tr(title, language), tr(text, language)
    if values:
        try:
            text = text % values
        except (KeyError, TypeError, ValueError):
            pass
    else:
        # No values to fill: still turn the escaped %% into a plain %.
        text = text.replace('%%', '%')
    return level, title, text


def bridge_notice(line):
    """Pop-up kind (+ values) for an important bridge log line, else None. Pure (tested)."""
    if 'FOREIGN MOTION' in line:
        return 'foreign', {}
    if 'DRIFT' in line:
        return 'drift', {}
    if 'FENCE' in line:
        return 'fence', {}
    if 'BATTERY LOW' in line:
        try:
            pct = int(float(line.split('BATTERY LOW:', 1)[1].split('%', 1)[0]))
        except (IndexError, ValueError):
            pct = 0
        return ('battery_critical' if pct <= 20 else 'battery_low'), {'p': pct}
    return None


def guard_notice(guard_text, since, goal_active, now):
    """'stuck' / 'cant_turn' / 'backout' / None from the guard's state. since = when the current
    STOP began (None if clear). Pure (tested)."""
    if guard_text.startswith('BACK OUT') and not guard_text.startswith('BACK OUT stopped'):
        return 'backout'
    if not goal_active or since is None or not guard_text.startswith('STOP'):
        return None
    if 'turn' in guard_text and now - since >= CANT_TURN_AFTER:
        return 'cant_turn'
    if now - since >= STUCK_AFTER:
        return 'stuck'
    return None


# ---------------------------------------------------------------------------------------------------
# 5. Commands: black-box recording, simulator, deploy, robot clean-up
# ---------------------------------------------------------------------------------------------------
# Topics recorded on the Dell during every navigation session (to analyse a stop or a near miss later).
RECORD_TOPICS = (
    '/tron/scan',
    '/tron/scan_obs',
    '/tron/scan_nav',
    '/cmd_vel',
    '/cmd_vel_nav',
    '/tron/guard',
    '/tron/loc_status',
    '/tron/odom',
    '/tf',
    '/tf_static',
    '/move_base/status',
    '/move_base/current_goal',
    '/move_base/GlobalPlanner/plan',
    '/tron_sim/events',
)
RECORD_SPLIT_MB = 100  # rosbag splits; only the newest RECORD_SPLITS are kept -> <= 500 MB per session
RECORD_SPLITS = 5


def record_command(master, own_ip, prefix):
    """Short black-box recording of a navigation session on this computer (not in the repo)."""
    return ros_env(master, own_ip) + 'exec rosbag record --lz4 --split --size=%d --max-splits=%d -o %s %s' % (
        RECORD_SPLIT_MB,
        RECORD_SPLITS,
        shlex.quote(str(prefix)),
        ' '.join(RECORD_TOPICS),
    )


def ros_env(master, own_ip):
    """Shell prefix: ROS Noetic environment, our tron_nav package, and which ROS master / own IP to use.
    Everything that runs ROS tools on the Dell starts with this.
    """
    return (
        'source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH='
        + shlex.quote(str(NAV_DIR))
        + '${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH} ROS_MASTER_URI='
        + shlex.quote(master)
        + ' ROS_IP='
        + shlex.quote(own_ip)
        + ' && unset ROS_HOSTNAME && '
    )


def sim_command(place, mode='normal'):
    """Shell command (run on the Dell) that starts tron_sim.launch with its own ROS master."""
    start = place.get('start') or [0.0, 0.0, 0.0]
    env = ros_env('http://127.0.0.1:%d' % SIM_MASTER_PORT, '127.0.0.1')
    # roslaunch starts its own master on the port; Ctrl+C (SIGINT) stops both.
    return (
        env
        + 'exec roslaunch -p %d tron_nav tron_sim.launch ' % SIM_MASTER_PORT
        + shlex.quote('place:=' + place['id'])
        + ' '
        + shlex.quote('start:=[%g, %g, %g]' % tuple(start[:3]))
        + ' '
        + shlex.quote('mode:=' + mode)
    )


def deploy_archive():
    """tar.gz bytes: tron_nav/ (without places' large files? they are small) + bridge files."""
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode='w:gz') as tar:
        tar.add(str(NAV_DIR), arcname='tron_nav', filter=lambda ti: None if '__pycache__' in ti.name else ti)
        for name in BRIDGE_FILES:
            if (BRIDGE_DIR / name).is_file():
                tar.add(str(BRIDGE_DIR / name), arcname='bridge/' + name)
    return buf.getvalue()


# Runs on the robot, reading the tar.gz from stdin: unpack to a temp folder, keep the previous
# tron_nav as tron_nav.old, put the new one in place, copy the bridge files, make scripts
# executable, run the bridge tests (the last line, "ALL PASSED", is checked by deploy()).
DEPLOY_REMOTE = (
    'set -e; tmp=$(mktemp -d); tar xzf - -C "$tmp"; mkdir -p ~/tron_ws ~/tron_bridge; '
    'rm -rf ~/tron_ws/tron_nav.old; [ -d ~/tron_ws/tron_nav ] && mv ~/tron_ws/tron_nav ~/tron_ws/tron_nav.old; '
    'mv "$tmp/tron_nav" ~/tron_ws/tron_nav; cp "$tmp"/bridge/* ~/tron_bridge/; rm -rf "$tmp"; '
    'chmod +x ~/tron_ws/tron_nav/scripts/*.py ~/tron_ws/tron_nav/tools/*.sh ~/tron_ws/tron_nav/tools/*.py; '
    'cd ~/tron_bridge && python3 test_bridge.py 2>&1 | tail -1'
)


# Stops only our own navigation on the robot (bridge, tron_nav launch and its nodes).
NAV_CLEANUP = (
    'pkill -INT -f "[t]ron_cmd_bridge.py" ; pkill -INT -f "[t]ron_nav.launch" ; sleep 4 ; '
    'pkill -f "[s]tart_nav.sh|[s]tart_bridge.sh|[t]ron_ws/tron_nav/scripts|[t]ron_nav/places/.*/nav.yaml|'
    '__name:=move_base|[t]ee .*tron_nav_logs" ; sleep 1 ; '
    'if pgrep -f "[t]ron_nav.launch|__name:=move_base|[t]ron_cmd_bridge" >/dev/null; then echo STILL_RUNNING; '
    'else echo CLEAN; fi'
)

# ---------------------------------------------------------------------------------------------------
# 6. Step buttons and their state colours
# ---------------------------------------------------------------------------------------------------
# Order of the step buttons (same order as `rows` in NavPanel.__init__).
STEP_KEYS = ('deploy', 'nav', 'rviz', 'home', 'loc', 'motion', 'stop')
START_SIGMA_XY = 0.15  # m   -> the localizer searches +-0.30 m around the start mark
START_SIGMA_YAW = 7.5  # deg -> +-15 deg
STEP_NAMES = {
    'deploy': '① Frissítés',
    'nav': '② Navigáció',
    'rviz': '③ RViz',
    'home': '⌂ Kezdőpont',
    'loc': '④ Helymeghatározás',
    'motion': '⑤ Mozgás',
    'stop': '⑥ Leállítás',
}


# A status text starts with a symbol: … busy, ● done, ! error, ↗ opened, ○ stopped.
STATE_STYLES = {'…': 'Busy.TButton', '●': 'Done.TButton', '!': 'Error.TButton', '↗': 'Done.TButton'}


def setup_button_styles(style):
    """Buttons show their own state: amber = running, green = done/running OK, red = error."""
    for name, bg, active in (
        ('Busy.TButton', '#ffd54f', '#ffca28'),
        ('Done.TButton', '#a5d6a7', '#81c784'),
        ('Error.TButton', '#ef9a9a', '#e57373'),
    ):
        style.configure(name, background=bg, font=('DejaVu Sans', 10, 'bold'), padding=8)
        style.map(name, background=[('active', active), ('pressed', active)])


def button_style(text):
    """Button style for a status text, chosen by its first character (…, ●, !, ↗)."""
    return STATE_STYLES.get(text[:1], 'TButton')


def step_color(text):
    """Text colour for a status text, chosen by its first character."""
    return {'●': '#16803c', '…': '#946200', '!': '#c62828', '↗': '#173b66'}.get(text[:1], '#666666')


# ---------------------------------------------------------------------------------------------------
# 7. Widgets
# ---------------------------------------------------------------------------------------------------
class NoticePopup:
    """A big, coloured, non-blocking pop-up window (on top) with a sound. One per kind."""

    def __init__(self, root, sound=lambda: True):
        """windows: open pop-up per kind; last: when each kind was last shown (cool-down)."""
        self.root = root
        self.sound_on = sound
        self.windows = {}
        self.last = {}

    def play(self, level):
        """Play the freedesktop sound for this level with paplay (error: twice); fall back to the Tk bell."""
        path = SOUND_DIR / NOTICE_SOUNDS[level]
        repeat = 2 if level == 'error' else 1
        try:
            if path.is_file():
                subprocess.Popen(
                    [
                        'bash',
                        '-c',
                        'for i in $(seq %d); do paplay %s; done' % (repeat, shlex.quote(str(path))),
                    ],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                return
        except OSError:
            pass
        for i in range(repeat):
            self.root.after(300 * i, self.root.bell)

    def show(self, kind, level, title, text, force=False, other=None):
        """Show a pop-up for `kind`, replacing an older one of the same kind.

        Skipped (returns False) if the same kind was shown less than NOTICE_COOLDOWN seconds ago,
        unless force=True. `other` = (title, text) in the other language, shown small below.
        Info pop-ups close themselves after 10 s; warnings and errors stay until OK.
        """
        now = time.time()
        if not force and now - self.last.get(kind, -1e9) < NOTICE_COOLDOWN:
            return False
        self.last[kind] = now
        old = self.windows.pop(kind, None)
        if old is not None:
            try:
                old.destroy()
            except tk.TclError:
                pass
        w = tk.Toplevel(self.root)
        w.title('TRON Control – ' + title)
        w.attributes('-topmost', True)
        w.resizable(False, False)
        colour = NOTICE_COLORS[level]
        tk.Label(
            w,
            text=title,
            bg=colour,
            fg='white',
            font=('DejaVu Sans', 20, 'bold'),
            padx=24,
            pady=14,
            anchor='w',
        ).pack(fill='x')
        tk.Label(
            w, text=text, font=('DejaVu Sans', 13), wraplength=520, justify='left', padx=24, pady=16
        ).pack(fill='x')
        if other:  # 1.6.4: the other language too (HU + EN)
            tk.Label(
                w,
                text=other[0] + ' – ' + other[1],
                font=('DejaVu Sans', 10),
                fg='#555555',
                wraplength=520,
                justify='left',
                padx=24,
            ).pack(fill='x', pady=(0, 8))
        tk.Label(w, text=time.strftime('%H:%M:%S'), fg='#666666', font=('DejaVu Sans', 9), padx=24).pack(
            anchor='w'
        )
        tk.Button(
            w,
            text='OK',
            command=w.destroy,
            font=('DejaVu Sans', 13, 'bold'),
            width=10,
            bg=colour,
            fg='white',
            activebackground=colour,
        ).pack(pady=(4, 16))
        self.windows[kind] = w
        if level == 'info':
            w.after(10000, lambda: w.winfo_exists() and w.destroy())
        if self.sound_on():
            self.play(level)
        return True


class NavPanel:
    """The Navigation tab. Holds the processes it started (self.procs) and the state shown on screen.

    Threading: button actions that wait (ssh, deploy) run in the app's worker thread via run_step();
    everything that touches Tk widgets goes through app.root.after(0, ...). on_status() and the
    watch_* methods run in the Tk main loop.
    """

    def __init__(self, app, parent, language_getter):
        """Build the tab: place/mode selectors, STOP button, the step buttons, status lines, live panel, log."""
        self.app = app
        self.lang = language_getter
        self.places = list_places()
        self.place_names = [p.get('name', p['id']) for p in self.places]
        self.place = tk.StringVar(value=self.place_names[0] if self.place_names else '')
        self.mode = tk.StringVar(value='robot')
        # Processes started by this tab, by key: nav, bridge, status, rviz, rec.
        self.procs = {}  # 'nav', 'bridge', 'status', 'rviz'
        self.tty = {}  # True: ssh -tt process (Ctrl-C goes through stdin to the robot)
        self.localized = False
        self.got_loc = False
        self.bridge_log_pos = 0
        self.nav_started = 0.0
        self.vars = {k: tk.StringVar(value=self.t('nem fut')) for k in ('loc', 'goal', 'motion', 'guard')}
        self.nav_mode = tk.StringVar(value='normal')
        self.sound = tk.BooleanVar(value=True)
        self.popup = NoticePopup(app.root, self.sound.get)
        self.goal_active = False
        self.guard_text, self.guard_since = '', None
        self.ever_localized = False
        t = self.t
        # Title. (t = short name for the translator, used for every widget text below.)
        ttk.Label(parent, text=t('NAVIGÁCIÓ • A ponttól B pontig'), style='Title.TLabel').pack(
            anchor='w', pady=(4, 8)
        )
        top = ttk.Frame(parent)
        top.pack(fill='x')
        # Row 1: place and real robot / simulation.
        ttk.Label(top, text=t('Helyszín:')).pack(side='left')
        ttk.Combobox(top, textvariable=self.place, values=self.place_names, state='readonly', width=18).pack(
            side='left', padx=8
        )
        ttk.Label(top, text=t('Üzemmód:')).pack(side='left', padx=(20, 0))
        ttk.Radiobutton(top, text=t('Valódi robot'), variable=self.mode, value='robot').pack(
            side='left', padx=6
        )
        ttk.Radiobutton(top, text=t('Szimuláció (Dell, robot nélkül)'), variable=self.mode, value='sim').pack(
            side='left', padx=6
        )
        # Row 2: Normal / Tight navigation mode, its live state label, sound on/off.
        modes = ttk.Frame(parent)
        modes.pack(fill='x', pady=(6, 0))
        ttk.Label(modes, text=t('Navigációs mód:'), font=('DejaVu Sans', 10, 'bold')).pack(side='left')
        ttk.Radiobutton(
            modes,
            text=t('Normál (min. 10 cm hely)'),
            variable=self.nav_mode,
            value='normal',
            command=self.change_mode,
        ).pack(side='left', padx=6)
        ttk.Radiobutton(
            modes,
            text=t('Szűk (folyosó, szlalom: min. 8 cm hely, lassabb fordulás)'),
            variable=self.nav_mode,
            value='tight',
            command=self.change_mode,
        ).pack(side='left', padx=6)
        self.mode_state = tk.StringVar(value='—')
        self.mode_label = tk.Label(
            modes,
            textvariable=self.mode_state,
            font=('DejaVu Sans', 10, 'bold'),
            padx=8,
            fg='white',
            bg='#666666',
        )
        self.mode_label.pack(side='left', padx=8)
        ttk.Checkbutton(modes, text=t('Hangjelzés'), variable=self.sound).pack(side='right')
        # The big red STOP button: always visible, above the steps.
        stop = tk.Button(
            parent,
            text=t('■  ÁLLJ'),
            command=self.stop_now,
            bg='#c62828',
            fg='white',
            activebackground='#8e0000',
            activeforeground='white',
            font=('DejaVu Sans', 16, 'bold'),
            height=1,
        )
        stop.pack(fill='x', pady=(10, 2))
        ttk.Label(
            parent,
            text=t('Cél törlése + mozgás tiltása. Végső vészfék: a távirányító (két kar benyomása).'),
            style='Sub.TLabel',
        ).pack(anchor='w')
        # Step buttons: (title, description, action) per row, plus a status text on the right.
        grid = ttk.Frame(parent)
        grid.pack(fill='x', pady=8)
        rows = [
            (
                '①  Navigáció frissítése a roboton',
                'A Dellen lévő navigációs kódot és hidat felmásolja a robotra, és lefuttatja a híd tesztjeit.',
                self.deploy,
            ),
            (
                '②  Navigáció indítása',
                'Valódi robot: előtte a Robot fülön ② ROS központ és ③ LiDAR. A robot ettől még nem mozdul.',
                self.start_nav,
            ),
            (
                '③  RViz megnyitása',
                '2D Pose Estimate = A pont (ahol a robot áll), 2D Nav Goal = B pont.',
                self.open_rviz,
            ),
            (
                '⌂  Kezdőpont (ahol a térképezés indult)',
                'Csak ha a robot ott áll, ahol a térképezés indult, annak irányába nézve (±0,3 m, ±15° finomítás). Máshol: RViz 2D Pose Estimate.',
                self.start_pose,
            ),
            (
                '④  Automatikus helymeghatározás',
                'Ha nem akarsz A pontot kattintani: a robot az egész térképen megkeresi magát. RViz-ben ellenőrizd!',
                self.global_localize,
            ),
            (
                '⑤  Mozgás engedélyezése',
                'Csak valódi robotnál. Elindítja a biztonságos hidat: max 0,3 m/s, kerítés, csak WALK módban és lokalizálva.',
                self.enable_motion,
            ),
            (
                '⑥  Navigáció leállítása',
                'Leállítja a hidat és a navigációt (a LiDAR fut tovább).',
                self.stop_nav,
            ),
        ]
        self.step = {}
        for i, ((title, desc, action), key) in enumerate(zip(rows, STEP_KEYS)):
            button = ttk.Button(grid, text=t(title), command=action, width=34)
            button.grid(row=i, column=0, sticky='ew', pady=3)
            desc_label = ttk.Label(grid, text=t(desc), wraplength=420)
            desc_label.grid(row=i, column=1, sticky='ew', padx=12)
            # responsive: the description wraps to the space it really has
            desc_label.bind(
                '<Configure>', lambda e, w=desc_label: w.configure(wraplength=max(200, e.width - 4))
            )
            var = tk.StringVar(value='—')
            label = ttk.Label(grid, textvariable=var, width=24, foreground='#666666')
            label.grid(row=i, column=2, sticky='w')
            # Whenever the status text changes, recolour the status text and the button.
            var.trace_add(
                'write',
                lambda *a, v=var, w=label, b=button: (
                    w.configure(foreground=step_color(v.get())),
                    b.configure(style=button_style(v.get())),
                ),
            )
            self.step[key] = var
        grid.columnconfigure(1, weight=1)
        # Status lines (localization, goal, motion, guard) and the live panel next to them.
        status = ttk.Frame(parent)
        status.pack(fill='x', pady=6)
        for i, (key, label) in enumerate(
            [('loc', 'Helyzet:'), ('goal', 'Cél:'), ('motion', 'Mozgás:'), ('guard', 'Akadályfigyelő:')]
        ):
            ttk.Label(status, text=t(label), font=('DejaVu Sans', 10, 'bold')).grid(
                row=i, column=0, sticky='w'
            )
            ttk.Label(status, textvariable=self.vars[key]).grid(row=i, column=1, sticky='w', padx=10)
        self.vars['motion'].set(t('tiltva'))
        status.columnconfigure(1, weight=1)
        livebox = ttk.LabelFrame(status, text=t('Mi történik most?'))
        livebox.grid(row=0, column=2, rowspan=4, sticky='nsew', padx=(16, 0))
        self.live_vars, self.live_labels = {}, {}
        for i, (key, name, algo) in enumerate(LIVE_STAGES):
            ttk.Label(livebox, text=t(name), font=('DejaVu Sans', 9, 'bold')).grid(
                row=i, column=0, sticky='w', padx=4
            )
            ttk.Label(livebox, text=t(algo), foreground='#555555', font=('DejaVu Sans', 8)).grid(
                row=i, column=1, sticky='w', padx=4
            )
            var = tk.StringVar(value='—')
            lab = ttk.Label(livebox, textvariable=var, width=40, font=('DejaVu Sans', 9))
            lab.grid(row=i, column=2, sticky='w', padx=4)
            self.live_vars[key], self.live_labels[key] = var, lab
        self.detailed = tk.BooleanVar(value=False)
        ttk.Checkbutton(livebox, text=t('Részletes napló'), variable=self.detailed).grid(
            row=len(LIVE_STAGES), column=0, columnspan=3, sticky='w', padx=4
        )
        self.live, self.last_loc, self.last_live_text = {}, {}, None
        # Navigation log: on screen and in ~/.local/state/tron-control/navigation_*.log.
        ttk.Label(parent, text=t('Navigációs napló'), font=('DejaVu Sans', 10, 'bold')).pack(
            anchor='w', pady=(6, 0)
        )
        self.logbox = tk.Text(
            parent, height=7, bg='#122338', fg='#d7e8f8', font=('DejaVu Sans Mono', 9), wrap='word'
        )
        self.logbox.pack(fill='both', expand=True, pady=4)
        self.logbox.tag_configure('err', foreground='#ff8a80')
        self.logbox.tag_configure('ok', foreground='#9be7a8')
        log_dir = Path.home() / '.local/state/tron-control'
        log_dir.mkdir(parents=True, exist_ok=True)
        self.logfile = log_dir / ('navigation_' + time.strftime('%Y%m%d_%H%M%S') + '.log')
        self.log(t('Navigációs napló: ') + str(self.logfile) + '\n')

    # ---- helpers
    def t(self, text):
        """Translate a UI text to the current language."""
        return tr(text, self.lang())

    def log(self, text):
        """Thread-safe: timestamped line in the tab's own log, its log file and the main log."""
        line = time.strftime('%H:%M:%S ') + text
        if not line.endswith('\n'):
            line += '\n'
        self.app.emit('log', text if text.endswith('\n') else text + '\n')

        def write():
            """Runs in the Tk main loop: colour the line (red error / green OK) and append it to the file."""
            tag = (
                'err'
                if ('HIBA' in text or 'ERROR' in text or 'FAILED' in text)
                else ('ok' if ('PASSED' in text or '●' in text) else '')
            )
            self.logbox.insert('end', line, tag)
            self.logbox.see('end')
            try:
                with open(self.logfile, 'a', encoding='utf-8') as f:
                    f.write(line)
            except OSError:
                pass

        self.app.root.after(0, write)

    def set_step(self, key, text, log=True):
        """Thread-safe status next to a button; also logged."""
        self.app.root.after(0, lambda: self.step[key].set(text))
        if log:
            self.log(self.t(STEP_NAMES[key]) + ': ' + text)

    def run_step(self, key, fn):
        """Run fn(ip) in the app's worker thread with visible status: … running, ● done, ! error."""

        def work(ip):
            """Worker thread: show "… in progress", run fn, then show its result or the error."""
            self.set_step(key, self.t('… folyamatban'))
            try:
                result = fn(ip)
            except Exception as ex:
                self.set_step(key, '! ' + self.t('hiba – lásd a naplót'), log=False)
                self.log('HIBA (' + self.t(STEP_NAMES[key]) + '): ' + str(ex))
                raise
            if result:
                self.set_step(key, result)

        self.app.task(work)

    def current_place(self):
        """The place dict selected in the combobox."""
        name = self.place.get()
        for p in self.places:
            if p.get('name', p['id']) == name:
                return p
        raise RuntimeError('No place selected')

    def alive(self, key):
        """Is the process started under `key` still running?"""
        p = self.procs.get(key)
        return p is not None and p.poll() is None

    def laptop_ip(self, robot_ip):
        """The Dell's own IP on the route to the robot (ROS_IP must be reachable from the robot)."""
        out = subprocess.check_output(['ip', '-j', 'route', 'get', robot_ip], text=True)
        return json.loads(out)[0]['prefsrc']

    def master(self):
        """(ROS master URI, own IP): the local simulator master or the robot's master."""
        if self.mode.get() == 'sim':
            return 'http://127.0.0.1:%d' % SIM_MASTER_PORT, '127.0.0.1'
        ip = self.app.host()
        return 'http://' + ip + ':11311', self.laptop_ip(ip)

    def spawn_logged(self, key, args, stdin=True):
        """Start a long-running process (nav, bridge) with its output in its own log file.
        ssh processes get a TTY, so interrupt() can send Ctrl+C through stdin to the robot side.
        """
        log_path = self.app.log_dir / ('nav_%s_%s.log' % (key, time.strftime('%Y%m%d_%H%M%S')))
        f = open(log_path, 'ab')
        p = subprocess.Popen(
            args, stdin=subprocess.PIPE if stdin else subprocess.DEVNULL, stdout=f, stderr=subprocess.STDOUT
        )
        self.procs[key] = p
        self.tty[key] = args[0] == 'ssh'
        self.app.process_logs['nav_' + key] = log_path
        self.log('%s: %s\n' % (key, log_path))
        return p

    def interrupt(self, key, wait=8):
        """Stop a process the gentle way (Ctrl+C), so roslaunch / the bridge can clean up (the bridge
        sends zero on exit). If it does not end within `wait` seconds it is terminated.
        """
        p = self.procs.get(key)
        if p is None or p.poll() is not None:
            return
        try:
            if self.tty.get(key) and p.stdin:
                p.stdin.write(b'\x03')
                p.stdin.flush()
            else:
                p.send_signal(signal.SIGINT)
            p.wait(timeout=wait)
        except (OSError, subprocess.TimeoutExpired):
            p.terminate()

    # ---- actions
    def deploy(self):
        """① Copy tron_nav + bridge to the robot (tar over ssh) and run the bridge unit tests there.
        Fails unless the tests print ALL PASSED. The previous copy is kept as ~/tron_ws/tron_nav.old.
        """

        def work(ip):
            """Worker thread: send the archive over ssh, check the remote test result."""
            self.log(self.t('Másolás a robotra: tron_nav + híd, utána a híd tesztjei…'))
            data = deploy_archive()
            r = subprocess.run(
                self.app.ssh_args(ip, DEPLOY_REMOTE),
                input=data,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=120,
            )
            text = (r.stdout + r.stderr).decode(errors='replace').strip()
            if r.returncode or 'ALL PASSED' not in text:
                raise RuntimeError('Deploy / bridge tests: ' + text[-400:])
            self.log('Navigáció frissítve a roboton; híd tesztjei: ' + text.splitlines()[-1])
            return '● ' + self.t('kész, tesztek OK') + time.strftime(' (%H:%M)')

        self.run_step('deploy', work)

    def start_nav(self):
        """② Start navigation. Simulation: tron_sim.launch on the Dell. Real robot: check that the LiDAR
        runs and mapping does not (navigation starts its own FAST-LIO), then start_nav.sh over ssh.
        The robot does not move: that needs ⑤.
        """
        if self.alive('nav'):
            messagebox.showinfo('TRON Control', self.t('A navigáció már fut.'))
            return
        place = self.current_place()
        if self.mode.get() == 'sim':
            self.spawn_logged('nav', ['bash', '-lc', sim_command(place, self.nav_mode.get())])
            self.set_step('nav', '… ' + self.t('indul (szimuláció)'))
            self.nav_started = time.time()
            self.app.root.after(3000, self.start_status)
            self.app.root.after(1000, self.watch_nav)
            return
        if not place.get('real_robot'):
            messagebox.showerror(
                'TRON Control',
                self.t(
                    'Ennek a helyszínnek a térképét nem a robot LiDAR-ja vette fel, ezért valódi robottal még nem használható. Előbb vegyél fel térképet a helyszínen.'
                ),
            )
            return
        mapping = self.app.processes.get('mapping')
        if mapping is not None and mapping.poll() is None:
            messagebox.showerror(
                'TRON Control',
                self.t(
                    'A térképezés (FAST-LIO) fut. Előbb állítsd le (⑥ a Robot fülön), mert a navigáció saját FAST-LIO-t indít.'
                ),
            )
            return

        def work(ip):
            # One ssh call: is mapping running? Does the LiDAR publish (IMU header within 6 s)?
            """Worker thread (real robot): pre-checks over ssh, then start navigation on the robot."""
            check = (
                'source '
                + shlex.quote('/home/guest/catkin_ws/devel_isolated/setup.bash')
                + ' && export ROS_MASTER_URI=http://'
                + ip
                + ':11311 && '
                'if pgrep -f "[l]aserMapping" >/dev/null; then echo MAPPING; fi; '
                'timeout 6 rostopic echo -n1 /livox/imu/header/seq >/dev/null 2>&1 && echo LIDAR_OK || echo NO_LIDAR'
            )
            out = self.app.remote(ip, check, timeout=25)
            if 'MAPPING' in out:
                raise RuntimeError(
                    self.t(
                        'A térképezés (FAST-LIO) fut. Előbb állítsd le (⑥ a Robot fülön), mert a navigáció saját FAST-LIO-t indít.'
                    )
                )
            if 'LIDAR_OK' not in out:
                raise RuntimeError(self.t('Nem fut a LiDAR a roboton. Robot fül: ② ROS központ, ③ LiDAR.'))
            command = robot_nav_command(place['id'], self.nav_mode.get())
            self.log(self.t('LiDAR fut, térképezés nem fut. Navigáció indítása: ') + command)
            self.spawn_logged('nav', self.app.ssh_args(ip, command, tty=True))
            self.nav_started = time.time()
            self.app.root.after(1000, self.watch_nav)
            time.sleep(8)
            self.app.root.after(0, self.start_status)
            return '… ' + self.t('indul, várj ~20 s')

        self.run_step('nav', work)

    def watch_nav(self):
        """Follows the navigation process: ● when the localizer answers, ! if the process exits."""
        p = self.procs.get('nav')
        if p is None:
            return
        if p.poll() is not None:
            if self.step['nav'].get().startswith('○'):
                return
            self.set_step('nav', '! ' + self.t('leállt (kód %s) – lásd a naplót') % p.returncode)
            path = self.app.process_logs.get('nav_nav')
            if path:
                try:
                    tail = open(path, 'rb').read()[-600:].decode(errors='replace')
                    self.log('HIBA – a navigáció kimenetének vége:\n' + tail)
                except OSError:
                    pass
            return
        # Running and the localizer has answered -> green. No answer within 60 s -> red.
        if self.got_loc and not self.step['nav'].get().startswith('●'):
            self.set_step('nav', '● ' + self.t('fut') + ' (%d s)' % (time.time() - self.nav_started))
        elif (
            not self.got_loc and time.time() - self.nav_started > 60 and '60 s' not in self.step['nav'].get()
        ):
            self.set_step('nav', '! ' + self.t('60 s után sincs válasz – lásd a naplót'))
        self.app.root.after(1000, self.watch_nav)

    def start_status(self):
        """Start nav_status.py (once) and its reader thread, and the black-box recording."""
        if self.alive('status'):
            return
        try:
            master, own_ip = self.master()
        except Exception as ex:
            self.log('status: ' + str(ex) + '\n')
            return
        script = NAV_DIR / 'tools' / 'nav_status.py'
        cmd = ros_env(master, own_ip) + 'exec python3 -u ' + shlex.quote(str(script))
        p = subprocess.Popen(
            ['bash', '-lc', cmd],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            bufsize=1,
        )
        self.procs['status'] = p
        threading.Thread(target=self.read_status, args=(p,), daemon=True).start()
        self.start_recording(master, own_ip)

    def start_recording(self, master, own_ip):
        """Start the rosbag black-box recording of this navigation session (once)."""
        if self.alive('rec'):
            return
        folder = self.app.log_dir / 'nav_recordings'
        try:
            folder.mkdir(parents=True, exist_ok=True)
            prefix = folder / time.strftime('nav_%Y%m%d_%H%M%S')
            self.procs['rec'] = subprocess.Popen(
                ['bash', '-lc', record_command(master, own_ip, prefix)],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            self.tty['rec'] = False
            self.log(self.t('Rögzítés (rosbag, max 500 MB): ') + str(folder))
        except OSError as ex:
            self.log('HIBA – rosbag: ' + str(ex))

    def read_status(self, p):
        """Reader thread: one JSON line from nav_status.py -> on_status() in the Tk main loop."""
        for line in p.stdout:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            self.app.root.after(0, lambda d=d: self.on_status(d))

    def on_status(self, d):
        """Handle one message from nav_status.py (Tk main loop). By "type":
        live  -> the "What is happening now?" panel (show_live)
        loc   -> localization state, button ④ / ⌂ status, lost pop-up
        goal  -> goal state, "reached" / "no path" pop-ups
        guard -> guard state, timers for the "stuck" / "cannot turn" pop-ups, back-out pop-up
        mode  -> Normal / Tight mode label
        sim, info -> just logged
        """
        kind = d.get('type')
        if kind == 'live':
            self.show_live(d)
            return
        if kind == 'loc':
            self.last_loc = d
            self.got_loc = True
            was = self.localized
            self.localized = bool(d.get('localized'))
            if self.localized and not was:
                self.set_step('loc', '● ' + self.t('lokalizálva') + ' (%.2f)' % d.get('score', 0.0))
            elif was and not self.localized:
                self.set_step('loc', '! ' + self.t('elvesztette a helyzetét'))
                self.notify('lost')
            pose = d.get('pose')
            text = self.t('lokalizálva') if self.localized else self.t('nincs lokalizálva')
            text += '  (%.2f)' % d.get('score', 0.0)
            if pose:
                text += '  x=%.2f y=%.2f %.0f°' % tuple(pose)
            self.vars['loc'].set(text + '  ' + d.get('msg', ''))
            msg = d.get('msg', '')
            # React once per new localizer message: ⌂ result, KEPT, or a failure on ④.
            if msg != getattr(self, 'last_loc_msg', ''):
                if msg.startswith('localized from start pose'):
                    self.set_step('home', '● ' + self.t('lokalizálva') + ' (%.2f)' % d.get('score', 0.0))
                elif msg.startswith('NO MATCH') and getattr(self, 'home_pending', False):
                    self.set_step(
                        'home',
                        '! '
                        + self.t('nem illeszkedik – jó helyen áll a robot? Próbáld 2D Pose Estimate-tel'),
                    )
                elif msg.startswith('KEPT'):
                    self.log('nav: ' + msg + '\n')
                    self.set_step(
                        'loc',
                        '● ' + self.t('a jó helyzet megmaradt') + ' (%.2f)' % d.get('score', 0.0),
                        log=False,
                    )
                if msg.startswith('localized from') or msg.startswith('NO MATCH'):
                    self.home_pending = False
            if (
                not self.localized
                and msg != getattr(self, 'last_loc_msg', '')
                and (
                    msg.startswith('AMBIGUOUS')
                    or msg.startswith('NO MATCH')
                    or msg.startswith('global search failed')
                )
            ):
                self.log('HIBA – ' + msg)
                short = {
                    'A': 'több hasonló hely – Kezdőpont vagy 2D Pose Estimate kell',
                    'N': 'nincs egyezés – pontosabb 2D Pose Estimate',
                    'g': 'nem találta – 2D Pose Estimate kell',
                }[msg[0]]
                self.set_step('loc', '! ' + self.t(short), log=False)
            self.last_loc_msg = msg
        elif kind == 'goal':
            status = d.get('status', '')
            self.vars['goal'].set(status + ('  ' + d['text'] if d.get('text') else ''))
            self.log(self.t('Cél: ') + status + (' ' + d['text'] if d.get('text') else ''))
            self.goal_active = status in ('ACTIVE', 'PENDING')
            if status == 'SUCCEEDED':
                self.notify('reached', force=True)
            elif status == 'ABORTED':
                self.notify('no_path', force=True)
        elif kind == 'guard':
            text = d.get('text', '')
            if text != self.vars['guard'].get():
                self.log(self.t('Akadályfigyelő: ') + text)
            if text.startswith('STOP'):
                if not self.guard_text.startswith('STOP'):
                    self.guard_since = time.time()
            elif not text.startswith('BACK OUT'):
                self.guard_since = None
            self.guard_text = text
            # Back-out pop-up at once; "stuck" / "cannot turn" are timed in show_live().
            if guard_notice(text, None, True, time.time()) == 'backout':
                self.notify('backout')
            self.vars['guard'].set(text)
        elif kind == 'mode':
            self.show_mode(d)
        elif kind in ('sim', 'info'):
            self.log('nav: ' + d.get('text', '') + '\n')

    def show_live(self, d):
        """Update the live panel; also raise "stuck" / "cannot turn" pop-ups once their timers run out."""
        self.live = d
        self.goal_active = d.get('goal_status') in ('ACTIVE', 'PENDING')
        kind = guard_notice(self.guard_text, self.guard_since, self.goal_active, time.time())
        if kind in ('stuck', 'cant_turn'):
            self.notify(kind, s=int(time.time() - self.guard_since))
        lines = live_lines(
            d, self.last_loc, self.vars['motion'].get() if self.alive('bridge') else '', self.t
        )
        for key, (text, colour) in lines.items():
            self.live_vars[key].set(text)
            self.live_labels[key].configure(foreground=colour)
        if self.detailed.get():
            summary = ' | '.join('%s: %s' % (self.t(name), lines[key][0]) for key, name, _ in LIVE_STAGES)
            if summary != self.last_live_text:
                self.log(summary)
        # Remembered even when not logging, so switching "Detailed log" on does not repeat a line.
        self.last_live_text = ' | '.join(
            '%s: %s' % (self.t(name), lines[key][0]) for key, name, _ in LIVE_STAGES
        )

    def notify(self, kind, force=False, **values):
        """Pop-up + sound + log line (thread: Tk main loop only)."""
        lang = self.lang()
        level, title, text = notice(kind, lang, **values)
        # The same notice in the other language (shown small under the main text).
        _, title2, text2 = notice(kind, 'hu' if lang == 'en' else 'en', **values)
        if self.popup.show(kind, level, title, text, force=force, other=(title2, text2)):
            self.log(('HIBA – ' if level == 'error' else '') + self.t('Értesítés: ') + title + ' – ' + text)

    def change_mode(self):
        """Normal / Tight radio button: switch now if navigation runs (answer arrives as a "mode" message),
        otherwise it is used at the next start.
        """
        mode = self.nav_mode.get()
        name = self.t({'normal': 'Normál', 'tight': 'Szűk'}[mode])
        self.log(
            self.t('Navigációs mód: ')
            + name
            + (
                self.t(' (min. 8 cm hely, lassabb fordulás)')
                if mode == 'tight'
                else self.t(' (min. 10 cm hely)')
            )
        )
        if self.alive('nav') and self.send('mode ' + mode):
            self.set_mode_label('… ' + name, '#946200')
        else:
            self.set_mode_label(name + self.t(' – a következő indításkor'), '#666666')

    def set_mode_label(self, text, colour):
        """Set the coloured mode label next to the radio buttons."""
        self.mode_state.set(text)
        self.mode_label.configure(bg=colour)

    def show_mode(self, d):
        """tron_mode's answer: green/amber label when active, red label + pop-up when it failed."""
        mode = d.get('mode', 'normal')
        name = self.t({'normal': 'Normál', 'tight': 'Szűk'}.get(mode, mode))
        if d.get('ok'):
            self.set_mode_label(
                '● ' + name + self.t(' mód aktív'), '#16803c' if mode == 'normal' else '#b26a00'
            )
            self.log(self.t('Navigációs mód aktív: ') + name + ' (' + d.get('msg', '') + ')')
        else:
            self.set_mode_label('! ' + name, '#c62828')
            self.notify('mode_fail', msg=d.get('msg', ''))

    def send(self, command):
        """Send one command line to nav_status.py. False if it is not running."""
        p = self.procs.get('status')
        if p is None or p.poll() is not None:
            return False
        try:
            p.stdin.write(command + '\n')
            p.stdin.flush()
            return True
        except OSError:
            return False

    def open_rviz(self):
        """③ Open RViz with the tron_nav configuration, connected to the right ROS master."""
        try:
            master, own_ip = self.master()
        except Exception as ex:
            messagebox.showerror('RViz', str(ex))
            return
        config = NAV_DIR / 'rviz' / 'tron_nav.rviz'
        cmd = ros_env(master, own_ip) + 'exec ' + shlex.join(['rviz', '-d', str(config)])
        self.procs['rviz'] = subprocess.Popen(
            ['bash', '-lc', cmd], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        self.set_step('rviz', '↗ ' + self.t('megnyitva') + time.strftime(' (%H:%M)'))
        self.start_status()

    def start_pose(self):
        """⌂ Send the place's start pose (where mapping began) as a confident initial pose. Retried once
        after 1.5 s in case nav_status.py was just started.
        """
        if not self.alive('nav'):
            messagebox.showinfo('TRON Control', self.t('Előbb indítsd el a navigációt (②).'))
            return
        try:
            command = start_pose_command(self.current_place())
        except (ValueError, RuntimeError):
            messagebox.showerror(
                'TRON Control', self.t('Ennek a helyszínnek nincs kezdőpontja (place.yaml: start).')
            )
            return
        self.start_status()
        self.home_pending = True
        self.last_loc_msg = None
        self.set_step('home', '… ' + self.t('kezdőpont elküldve, illesztés…'))
        self.log(self.t('Kezdőpont: ') + command + '\n')
        if not self.send(command):
            self.app.root.after(1500, lambda: self.send(command))

    def global_localize(self):
        """④ Ask the localizer to search the whole map (result arrives as a "loc" message)."""
        if not self.alive('nav'):
            messagebox.showinfo('TRON Control', self.t('Előbb indítsd el a navigációt (②).'))
            return
        self.start_status()
        self.set_step('loc', '… ' + self.t('keresés az egész térképen'))
        if not self.send('global'):
            self.app.root.after(1500, lambda: self.send('global'))

    def enable_motion(self):
        """⑤ Start the safe bridge on the robot — the only step that lets the robot move.

        Refused in simulation, before navigation runs, and while not localized. The operator must
        confirm the safety checklist in a yes/no dialog first.
        """
        if self.mode.get() == 'sim':
            messagebox.showinfo(
                'TRON Control',
                self.t(
                    'Szimulációban nincs mozgásengedélyezés: a szimulált robot magától követi a parancsokat.'
                ),
            )
            return
        if not self.alive('nav'):
            messagebox.showerror('TRON Control', self.t('Előbb indítsd el a navigációt (②).'))
            return
        if not self.localized:
            messagebox.showerror(
                'TRON Control',
                self.t(
                    'A robot még nincs lokalizálva. Adj meg A pontot RViz-ben (2D Pose Estimate) vagy használd a ④ gombot.'
                ),
            )
            return
        if self.alive('bridge'):
            return
        if not messagebox.askyesno(
            self.t('Mozgás engedélyezése'),
            self.t(
                'Biztonsági ellenőrzés — csak akkor igen, ha MINDEGYIK igaz:\n\n• A robot áll, WALK módban van (L1+△).\n• Valaki a távirányítónál van, és tudja a vészféket (két kar benyomása).\n• A robot körül és az útvonalon nincs ember.\n• RViz-ben a piros pontok a térkép falaira esnek (jó a helyzet).\n\nMehet a mozgás engedélyezése?'
            ),
            icon='warning',
        ):
            return
        place = self.current_place()
        ip = self.app.host()
        self.bridge_log_pos = 0
        self.spawn_logged(
            'bridge',
            self.app.ssh_args(
                ip,
                robot_bridge_command(
                    place.get('fence', 3.0), place.get('fence_max', 8.0), place.get('fence_margin', 1.5)
                ),
                tty=True,
            ),
        )
        self.vars['motion'].set(
            self.t('ENGEDÉLYEZVE')
            + '  (max 0,3 m/s; '
            + self.t('kerítés: célonként, cél + %(margin)g m, max %(max)g m')
            % {'margin': place.get('fence_margin', 1.5), 'max': place.get('fence_max', 8.0)}
            + ')'
        )
        self.set_step('motion', '● ' + self.t('ENGEDÉLYEZVE'))
        self.app.root.after(1000, self.watch_bridge)

    def watch_bridge(self):
        """Once a second while the bridge runs: read its new log lines. When it ends: show "disabled"."""
        if self.alive('bridge'):
            self.scan_bridge_log()
            self.app.root.after(1000, self.watch_bridge)
        else:
            self.vars['motion'].set(self.t('tiltva'))
            if self.step['motion'].get().startswith('●'):
                self.set_step('motion', '○ ' + self.t('tiltva'))

    def scan_bridge_log(self):
        """Show the bridge's important events (fence, drift, blocked) in the tab."""
        path = self.app.process_logs.get('nav_bridge')
        if not path:
            return
        try:
            with open(path, 'rb') as f:
                f.seek(self.bridge_log_pos)
                data = f.read().decode(errors='replace')
                self.bridge_log_pos = f.tell()
        except OSError:
            return
        # Only lines added since the last call (bridge_log_pos).
        for line in data.splitlines():
            found = bridge_notice(line)
            if found:
                self.notify(found[0], **found[1])
            if 'BATTERY LOW' in line:
                self.log('HIBA – ' + line.split(' ', 1)[-1])
            if 'FENCE' in line:
                self.log(
                    'HIBA – '
                    + self.t('kerítés: a robot túl messzire ment az indulási ponttól, mozgás lezárva. Új cél vagy ⑤ újra.')
                )
                self.set_step('motion', '! ' + self.t('kerítés – lezárva'), log=False)
            elif 'FOREIGN MOTION' in line:
                # Faster than navigation ever drives: the remote (or the robot itself) moves it.
                self.send('cancel')
                self.log(
                    'HIBA – '
                    + self.t(
                        'A robot gyorsabban mozog, mint amit a navigáció küld (távirányító vagy saját mozgás): cél törölve, mozgás lezárva. Új céllal folytatható.'
                    )
                )
                self.set_step('motion', '! ' + self.t('idegen mozgás – lezárva'), log=False)
            elif 'DRIFT' in line:
                self.log(
                    'HIBA – '
                    + self.t(
                        'A robot magától gurul (elmászott a nullpont): ÁLLJ, ültesd le, zero kalibráció, állítsd fel újra.'
                    )
                )
                self.set_step('motion', '! ' + self.t('gurul – kalibráld'), log=False)
            elif 'new goal' in line:
                self.log(line.split(' ', 1)[-1])
                if self.step['motion'].get().startswith('!'):
                    self.set_step('motion', '● ' + self.t('ENGEDÉLYEZVE'), log=False)

    def stop_now(self):
        """■ STOP: cancel the goal and stop the bridge (which sends zero). Navigation keeps running."""
        self.send('cancel')
        self.interrupt('bridge', wait=5)
        self.vars['motion'].set(self.t('tiltva'))
        self.log(self.t('ÁLLJ: cél törölve, mozgás tiltva.\n'))
        if self.step['motion'].get().startswith('●'):
            self.set_step('motion', '○ ' + self.t('tiltva (ÁLLJ)'))

    def stop_nav(self):
        """⑥ Stop bridge, navigation, recording and status helper (in a thread: it can take ~30 s)."""
        self.set_step('stop', '… ' + self.t('leállítás'))

        def work():
            """Same order as shutdown(): cancel goal, bridge first, then the rest."""
            self.send('cancel')
            self.interrupt('bridge', wait=5)
            self.interrupt('nav', wait=20)
            self.interrupt('rec', wait=5)
            self.cleanup_robot()
            p = self.procs.get('status')
            if p and p.poll() is None:
                p.terminate()
            self.app.root.after(0, lambda: [v.set(self.t('nem fut')) for v in self.vars.values()])
            self.set_step('nav', '○ ' + self.t('leállítva'))
            self.set_step('stop', '● ' + self.t('kész') + time.strftime(' (%H:%M)'))
            self.got_loc = self.localized = False

        threading.Thread(target=work, daemon=True).start()

    def cleanup_robot(self):
        """Make sure nothing of OUR navigation is left on the robot (e.g. when the ROS master
        stopped first, roslaunch can be orphaned). Only tron_nav / tron_bridge processes."""
        if self.mode.get() == 'sim':
            return
        try:
            ip = self.app.host()
            out = self.app.remote(ip, NAV_CLEANUP, timeout=30)
            self.log(
                self.t('Roboton visszamaradt navigáció: ') + (out or '').strip().splitlines()[-1]
                if (out or '').strip()
                else self.t('Roboton visszamaradt navigáció: nincs')
            )
        except Exception as ex:
            self.log('HIBA – ' + self.t('a robot ellenőrzése nem sikerült: ') + str(ex))

    def running(self):
        """True while navigation or the bridge runs (used before closing the window)."""
        return self.alive('nav') or self.alive('bridge')

    def anything_running(self):
        """True while any process started by this tab runs."""
        return any(self.alive(k) for k in ('nav', 'bridge', 'status', 'rviz', 'rec'))

    def shutdown(self):
        """Blocking (call from a worker thread): stop everything this tab started, safest first:
        goal cancel, bridge (sends zero velocity on exit), navigation, leftovers on the robot, RViz.
        Never touches the LimX controller. Every step has a timeout."""
        if self.alive('nav') or self.alive('bridge'):
            self.send('cancel')
            self.interrupt('bridge', wait=5)
            self.interrupt('nav', wait=20)
            self.cleanup_robot()
        self.interrupt('rec', wait=5)
        for key in ('status', 'rviz'):
            p = self.procs.get(key)
            if p and p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    p.kill()
