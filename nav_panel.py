"""TRON Control • Navigation tab (A→B) — real robot or local 2D simulator, standard library only.

Everything the demo needs without Claude:
  place (Labor / Campus) → update robot → start navigation → RViz (A = 2D Pose Estimate,
  B = 2D Nav Goal) → enable motion (safe bridge) → STOP / end.
Safety stays in the robot-side code: bridge (30 Hz, 0.3 s watchdog, WALK-only, max 0.3 m/s,
localization gate, geofence), tron_guard (stops before obstacles), virtual walls (nav map).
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

APP_DIR = Path(__file__).resolve().parent
NAV_DIR = APP_DIR / 'tron_nav'
BRIDGE_DIR = APP_DIR / 'bridge'
ROBOT_NAV = '~/tron_ws/tron_nav'
SIM_MASTER_PORT = 11323
BRIDGE_FILES = ('tron_cmd_bridge.py', 'test_bridge.py', 'livox_live_view.py', 'live_view.rviz')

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
    '④  Automatikus helymeghatározás': '④  Automatic localization',
    'Ha nem akarsz A pontot kattintani: a robot az egész térképen megkeresi magát. RViz-ben ellenőrizd!': 'If you do not want to click point A: the robot searches the whole map. Check it in RViz!',
    '⑤  Mozgás engedélyezése': '⑤  Enable motion',
    'Csak valódi robotnál. Elindítja a biztonságos hidat: max 0,3 m/s, kerítés, csak WALK módban és lokalizálva.': 'Real robot only. Starts the safe bridge: max 0.3 m/s, fence, only in WALK mode and localized.',
    '■  ÁLLJ': '■  STOP',
    'Cél törlése + mozgás tiltása. Végső vészfék: a távirányító (két kar benyomása).': 'Cancels the goal and disables motion. Final emergency stop: the remote (press both sticks).',
    '⑥  Navigáció leállítása': '⑥  Stop navigation',
    'Leállítja a hidat és a navigációt (a LiDAR fut tovább).': 'Stops the bridge and navigation (LiDAR keeps running).',
    'Helyzet:': 'Localization:', 'Cél:': 'Goal:', 'Mozgás:': 'Motion:', 'Akadályfigyelő:': 'Obstacle guard:',
    'nem fut': 'not running', 'tiltva': 'disabled', 'ENGEDÉLYEZVE': 'ENABLED', 'nincs': 'none',
    'lokalizálva': 'localized', 'nincs lokalizálva': 'not localized',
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
    'Navigációs napló': 'Navigation log', 'Navigációs napló: ': 'Navigation log: ',
    '… folyamatban': '… in progress', 'hiba – lásd a naplót': 'error – see the log',
    'Másolás a robotra: tron_nav + híd, utána a híd tesztjei…': 'Copying to the robot: tron_nav + bridge, then the bridge tests…',
    'kész, tesztek OK': 'done, tests OK', 'indul (szimuláció)': 'starting (simulation)', 'indul, várj ~20 s': 'starting, wait ~20 s',
    'LiDAR fut, térképezés nem fut. Navigáció indítása: ': 'LiDAR running, mapping not running. Starting navigation: ',
    'leállt (kód %s) – lásd a naplót': 'exited (code %s) – see the log', 'fut': 'running',
    '60 s után sincs válasz – lásd a naplót': 'no answer after 60 s – see the log',
    'elvesztette a helyzetét': 'lost its position', 'megnyitva': 'opened', 'keresés az egész térképen': 'searching the whole map',
    'tiltva (ÁLLJ)': 'disabled (STOP)', 'leállítva': 'stopped', 'leállítás': 'stopping', 'kész': 'done',
    'Cél: ': 'Goal: ',
    'több hasonló hely – 2D Pose Estimate kell': 'several look-alike places – give a 2D Pose Estimate',
    'nincs egyezés – pontosabb 2D Pose Estimate': 'no match – more precise 2D Pose Estimate',
    'nem találta – 2D Pose Estimate kell': 'not found – give a 2D Pose Estimate',
    'Roboton visszamaradt navigáció: ': 'Navigation left on the robot: ',
    'Roboton visszamaradt navigáció: nincs': 'Navigation left on the robot: none',
    'a robot ellenőrzése nem sikerült: ': 'could not check the robot: ',
    'kerítés: a robot túl messzire ment, mozgás lezárva. Új cél vagy ⑤ újra.': 'fence: the robot went too far, motion locked. New goal or ⑤ again.',
    'kerítés – lezárva': 'fence – locked',
    'A robot magától gurul (elmászott a nullpont): ÁLLJ, ültesd le, zero kalibráció, állítsd fel újra.': 'The robot rolls by itself (zero drifted): STOP, sit it down, zero calibration, stand it up again.',
    'gurul – kalibráld': 'rolling – recalibrate',
    'kerítés: célonként, cél + 1,5 m, max 8 m': 'fence: per goal, goal + 1.5 m, max 8 m', 'Akadályfigyelő: ': 'Obstacle guard: ',
    '① Frissítés': '① Update', '② Navigáció': '② Navigation', '③ RViz': '③ RViz', '④ Helymeghatározás': '④ Localization',
    '⑤ Mozgás': '⑤ Motion', '⑥ Leállítás': '⑥ Stop',
}


def tr(text, language):
    return TEXTS_EN.get(text, text) if language == 'en' else text


def read_place(folder):
    """Minimal reader for place.yaml (flat key: value, lists in [..]); no PyYAML needed."""
    data = {'folder': str(folder), 'name': Path(folder).name}
    for line in (Path(folder) / 'place.yaml').read_text(encoding='utf-8').splitlines():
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
    places = []
    root = Path(nav_dir) / 'places'
    if root.is_dir():
        # lab first: it is the default and the only place with a real-robot map so far
        for folder in sorted(root.iterdir(), key=lambda f: (f.name != 'lab', f.name)):
            if (folder / 'place.yaml').is_file():
                places.append(read_place(folder))
    return places


def robot_nav_command(place_id):
    return 'bash ' + ROBOT_NAV + '/tools/start_nav.sh ' + shlex.quote('place:=' + place_id)


def robot_bridge_command(fence):
    return 'FENCE=' + shlex.quote('%g' % float(fence)) + ' bash ' + ROBOT_NAV + '/tools/start_bridge.sh'


def ros_env(master, own_ip):
    return ('source /opt/ros/noetic/setup.bash && export ROS_PACKAGE_PATH=' + shlex.quote(str(NAV_DIR)) +
            '${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH} ROS_MASTER_URI=' + shlex.quote(master) +
            ' ROS_IP=' + shlex.quote(own_ip) + ' && unset ROS_HOSTNAME && ')


def sim_command(place):
    start = place.get('start') or [0.0, 0.0, 0.0]
    env = ros_env('http://127.0.0.1:%d' % SIM_MASTER_PORT, '127.0.0.1')
    # roslaunch starts its own master on the port; Ctrl+C (SIGINT) stops both.
    return (env + 'exec roslaunch -p %d tron_nav tron_sim.launch ' % SIM_MASTER_PORT +
            shlex.quote('place:=' + place['id']) + ' ' +
            shlex.quote('start:=[%g, %g, %g]' % tuple(start[:3])))


def deploy_archive():
    """tar.gz bytes: tron_nav/ (without places' large files? they are small) + bridge files."""
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode='w:gz') as tar:
        tar.add(str(NAV_DIR), arcname='tron_nav', filter=lambda ti: None if '__pycache__' in ti.name else ti)
        for name in BRIDGE_FILES:
            if (BRIDGE_DIR / name).is_file():
                tar.add(str(BRIDGE_DIR / name), arcname='bridge/' + name)
    return buf.getvalue()


DEPLOY_REMOTE = ('set -e; tmp=$(mktemp -d); tar xzf - -C "$tmp"; mkdir -p ~/tron_ws ~/tron_bridge; '
                 'rm -rf ~/tron_ws/tron_nav.old; [ -d ~/tron_ws/tron_nav ] && mv ~/tron_ws/tron_nav ~/tron_ws/tron_nav.old; '
                 'mv "$tmp/tron_nav" ~/tron_ws/tron_nav; cp "$tmp"/bridge/* ~/tron_bridge/; rm -rf "$tmp"; '
                 'chmod +x ~/tron_ws/tron_nav/scripts/*.py ~/tron_ws/tron_nav/tools/*.sh ~/tron_ws/tron_nav/tools/*.py; '
                 'cd ~/tron_bridge && python3 test_bridge.py 2>&1 | tail -1')


# Stops only our own navigation on the robot (bridge, tron_nav launch and its nodes).
NAV_CLEANUP = ('pkill -INT -f "[t]ron_cmd_bridge.py" ; pkill -INT -f "[t]ron_nav.launch" ; sleep 4 ; '
               'pkill -f "[s]tart_nav.sh|[s]tart_bridge.sh|[t]ron_ws/tron_nav/scripts|[t]ron_nav/places/.*/nav.yaml|'
               '__name:=move_base|[t]ee .*tron_nav_logs" ; sleep 1 ; '
               'if pgrep -f "[t]ron_nav.launch|__name:=move_base|[t]ron_cmd_bridge" >/dev/null; then echo STILL_RUNNING; '
               'else echo CLEAN; fi')

STEP_KEYS = ('deploy', 'nav', 'rviz', 'loc', 'motion', 'stop')
STEP_NAMES = {'deploy': '① Frissítés', 'nav': '② Navigáció', 'rviz': '③ RViz', 'loc': '④ Helymeghatározás',
              'motion': '⑤ Mozgás', 'stop': '⑥ Leállítás'}


STATE_STYLES = {'…': 'Busy.TButton', '●': 'Done.TButton', '!': 'Error.TButton', '↗': 'Done.TButton'}


def setup_button_styles(style):
    """Buttons show their own state: amber = running, green = done/running OK, red = error."""
    for name, bg, active in (('Busy.TButton', '#ffd54f', '#ffca28'), ('Done.TButton', '#a5d6a7', '#81c784'),
                             ('Error.TButton', '#ef9a9a', '#e57373')):
        style.configure(name, background=bg, font=('DejaVu Sans', 10, 'bold'), padding=8)
        style.map(name, background=[('active', active), ('pressed', active)])


def button_style(text):
    return STATE_STYLES.get(text[:1], 'TButton')


def step_color(text):
    return {'●': '#16803c', '…': '#946200', '!': '#c62828', '↗': '#173b66'}.get(text[:1], '#666666')


class NavPanel:
    def __init__(self, app, parent, language_getter):
        self.app = app
        self.lang = language_getter
        self.places = list_places()
        self.place_names = [p.get('name', p['id']) for p in self.places]
        self.place = tk.StringVar(value=self.place_names[0] if self.place_names else '')
        self.mode = tk.StringVar(value='robot')
        self.procs = {}          # 'nav', 'bridge', 'status', 'rviz'
        self.tty = {}            # True: ssh -tt process (Ctrl-C goes through stdin to the robot)
        self.localized = False
        self.got_loc = False
        self.bridge_log_pos = 0
        self.nav_started = 0.0
        self.vars = {k: tk.StringVar(value=self.t('nem fut')) for k in ('loc', 'goal', 'motion', 'guard')}
        t = self.t
        ttk.Label(parent, text=t('NAVIGÁCIÓ • A ponttól B pontig'), style='Title.TLabel').pack(anchor='w', pady=(4, 8))
        top = ttk.Frame(parent)
        top.pack(fill='x')
        ttk.Label(top, text=t('Helyszín:')).pack(side='left')
        ttk.Combobox(top, textvariable=self.place, values=self.place_names, state='readonly', width=18).pack(side='left', padx=8)
        ttk.Label(top, text=t('Üzemmód:')).pack(side='left', padx=(20, 0))
        ttk.Radiobutton(top, text=t('Valódi robot'), variable=self.mode, value='robot').pack(side='left', padx=6)
        ttk.Radiobutton(top, text=t('Szimuláció (Dell, robot nélkül)'), variable=self.mode, value='sim').pack(side='left', padx=6)
        stop = tk.Button(parent, text=t('■  ÁLLJ'), command=self.stop_now, bg='#c62828', fg='white',
                         activebackground='#8e0000', activeforeground='white', font=('DejaVu Sans', 16, 'bold'), height=1)
        stop.pack(fill='x', pady=(10, 2))
        ttk.Label(parent, text=t('Cél törlése + mozgás tiltása. Végső vészfék: a távirányító (két kar benyomása).'),
                  style='Sub.TLabel').pack(anchor='w')
        grid = ttk.Frame(parent)
        grid.pack(fill='x', pady=8)
        rows = [
            ('①  Navigáció frissítése a roboton', 'A Dellen lévő navigációs kódot és hidat felmásolja a robotra, és lefuttatja a híd tesztjeit.', self.deploy),
            ('②  Navigáció indítása', 'Valódi robot: előtte a Robot fülön ② ROS központ és ③ LiDAR. A robot ettől még nem mozdul.', self.start_nav),
            ('③  RViz megnyitása', '2D Pose Estimate = A pont (ahol a robot áll), 2D Nav Goal = B pont.', self.open_rviz),
            ('④  Automatikus helymeghatározás', 'Ha nem akarsz A pontot kattintani: a robot az egész térképen megkeresi magát. RViz-ben ellenőrizd!', self.global_localize),
            ('⑤  Mozgás engedélyezése', 'Csak valódi robotnál. Elindítja a biztonságos hidat: max 0,3 m/s, kerítés, csak WALK módban és lokalizálva.', self.enable_motion),
            ('⑥  Navigáció leállítása', 'Leállítja a hidat és a navigációt (a LiDAR fut tovább).', self.stop_nav),
        ]
        self.step = {}
        for i, ((title, desc, action), key) in enumerate(zip(rows, STEP_KEYS)):
            button = ttk.Button(grid, text=t(title), command=action, width=34)
            button.grid(row=i, column=0, sticky='ew', pady=3)
            desc_label = ttk.Label(grid, text=t(desc), wraplength=420)
            desc_label.grid(row=i, column=1, sticky='ew', padx=12)
            # responsive: the description wraps to the space it really has
            desc_label.bind('<Configure>', lambda e, w=desc_label: w.configure(wraplength=max(200, e.width - 4)))
            var = tk.StringVar(value='—')
            label = ttk.Label(grid, textvariable=var, width=24, foreground='#666666')
            label.grid(row=i, column=2, sticky='w')
            var.trace_add('write', lambda *a, v=var, w=label, b=button: (w.configure(foreground=step_color(v.get())),
                                                                       b.configure(style=button_style(v.get()))))
            self.step[key] = var
        grid.columnconfigure(1, weight=1)
        status = ttk.Frame(parent)
        status.pack(fill='x', pady=6)
        for i, (key, label) in enumerate([('loc', 'Helyzet:'), ('goal', 'Cél:'), ('motion', 'Mozgás:'), ('guard', 'Akadályfigyelő:')]):
            ttk.Label(status, text=t(label), font=('DejaVu Sans', 10, 'bold')).grid(row=i, column=0, sticky='w')
            ttk.Label(status, textvariable=self.vars[key]).grid(row=i, column=1, sticky='w', padx=10)
        self.vars['motion'].set(t('tiltva'))
        ttk.Label(parent, text=t('Navigációs napló'), font=('DejaVu Sans', 10, 'bold')).pack(anchor='w', pady=(6, 0))
        self.logbox = tk.Text(parent, height=9, bg='#122338', fg='#d7e8f8', font=('DejaVu Sans Mono', 9), wrap='word')
        self.logbox.pack(fill='both', expand=True, pady=4)
        self.logbox.tag_configure('err', foreground='#ff8a80')
        self.logbox.tag_configure('ok', foreground='#9be7a8')
        log_dir = Path.home() / '.local/state/tron-control'
        log_dir.mkdir(parents=True, exist_ok=True)
        self.logfile = log_dir / ('navigation_' + time.strftime('%Y%m%d_%H%M%S') + '.log')
        self.log(t('Navigációs napló: ') + str(self.logfile) + '\n')

    # ---- helpers
    def t(self, text):
        return tr(text, self.lang())

    def log(self, text):
        """Thread-safe: timestamped line in the tab's own log, its log file and the main log."""
        line = time.strftime('%H:%M:%S ') + text
        if not line.endswith('\n'):
            line += '\n'
        self.app.emit('log', text if text.endswith('\n') else text + '\n')
        def write():
            tag = 'err' if ('HIBA' in text or 'ERROR' in text or 'FAILED' in text) else ('ok' if ('PASSED' in text or '●' in text) else '')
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
        name = self.place.get()
        for p in self.places:
            if p.get('name', p['id']) == name:
                return p
        raise RuntimeError('No place selected')

    def alive(self, key):
        p = self.procs.get(key)
        return p is not None and p.poll() is None

    def laptop_ip(self, robot_ip):
        out = subprocess.check_output(['ip', '-j', 'route', 'get', robot_ip], text=True)
        return json.loads(out)[0]['prefsrc']

    def master(self):
        if self.mode.get() == 'sim':
            return 'http://127.0.0.1:%d' % SIM_MASTER_PORT, '127.0.0.1'
        ip = self.app.host()
        return 'http://' + ip + ':11311', self.laptop_ip(ip)

    def spawn_logged(self, key, args, stdin=True):
        log_path = self.app.log_dir / ('nav_%s_%s.log' % (key, time.strftime('%Y%m%d_%H%M%S')))
        f = open(log_path, 'ab')
        p = subprocess.Popen(args, stdin=subprocess.PIPE if stdin else subprocess.DEVNULL, stdout=f, stderr=subprocess.STDOUT)
        self.procs[key] = p
        self.tty[key] = args[0] == 'ssh'
        self.app.process_logs['nav_' + key] = log_path
        self.log('%s: %s\n' % (key, log_path))
        return p

    def interrupt(self, key, wait=8):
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
        def work(ip):
            self.log(self.t('Másolás a robotra: tron_nav + híd, utána a híd tesztjei…'))
            data = deploy_archive()
            r = subprocess.run(self.app.ssh_args(ip, DEPLOY_REMOTE), input=data, stdout=subprocess.PIPE,
                               stderr=subprocess.PIPE, timeout=120)
            text = (r.stdout + r.stderr).decode(errors='replace').strip()
            if r.returncode or 'ALL PASSED' not in text:
                raise RuntimeError('Deploy / bridge tests: ' + text[-400:])
            self.log('Navigáció frissítve a roboton; híd tesztjei: ' + text.splitlines()[-1])
            return '● ' + self.t('kész, tesztek OK') + time.strftime(' (%H:%M)')
        self.run_step('deploy', work)

    def start_nav(self):
        if self.alive('nav'):
            messagebox.showinfo('TRON Control', self.t('A navigáció már fut.'))
            return
        place = self.current_place()
        if self.mode.get() == 'sim':
            self.spawn_logged('nav', ['bash', '-lc', sim_command(place)])
            self.set_step('nav', '… ' + self.t('indul (szimuláció)'))
            self.nav_started = time.time()
            self.app.root.after(3000, self.start_status)
            self.app.root.after(1000, self.watch_nav)
            return
        if not place.get('real_robot'):
            messagebox.showerror('TRON Control', self.t('Ennek a helyszínnek a térképét nem a robot LiDAR-ja vette fel, ezért valódi robottal még nem használható. Előbb vegyél fel térképet a helyszínen.'))
            return
        mapping = self.app.processes.get('mapping')
        if mapping is not None and mapping.poll() is None:
            messagebox.showerror('TRON Control', self.t('A térképezés (FAST-LIO) fut. Előbb állítsd le (⑥ a Robot fülön), mert a navigáció saját FAST-LIO-t indít.'))
            return

        def work(ip):
            check = ('source ' + shlex.quote('/home/guest/catkin_ws/devel_isolated/setup.bash') +
                     ' && export ROS_MASTER_URI=http://' + ip + ':11311 && '
                     'if pgrep -f "[l]aserMapping" >/dev/null; then echo MAPPING; fi; '
                     'timeout 6 rostopic echo -n1 /livox/imu/header/seq >/dev/null 2>&1 && echo LIDAR_OK || echo NO_LIDAR')
            out = self.app.remote(ip, check, timeout=25)
            if 'MAPPING' in out:
                raise RuntimeError(self.t('A térképezés (FAST-LIO) fut. Előbb állítsd le (⑥ a Robot fülön), mert a navigáció saját FAST-LIO-t indít.'))
            if 'LIDAR_OK' not in out:
                raise RuntimeError(self.t('Nem fut a LiDAR a roboton. Robot fül: ② ROS központ, ③ LiDAR.'))
            self.log(self.t('LiDAR fut, térképezés nem fut. Navigáció indítása: ') + robot_nav_command(place['id']))
            self.spawn_logged('nav', self.app.ssh_args(ip, robot_nav_command(place['id']), tty=True))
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
        if self.got_loc and not self.step['nav'].get().startswith('●'):
            self.set_step('nav', '● ' + self.t('fut') + ' (%d s)' % (time.time() - self.nav_started))
        elif not self.got_loc and time.time() - self.nav_started > 60 and '60 s' not in self.step['nav'].get():
            self.set_step('nav', '! ' + self.t('60 s után sincs válasz – lásd a naplót'))
        self.app.root.after(1000, self.watch_nav)

    def start_status(self):
        if self.alive('status'):
            return
        try:
            master, own_ip = self.master()
        except Exception as ex:
            self.log('status: ' + str(ex) + '\n')
            return
        script = NAV_DIR / 'tools' / 'nav_status.py'
        cmd = ros_env(master, own_ip) + 'exec python3 -u ' + shlex.quote(str(script))
        p = subprocess.Popen(['bash', '-lc', cmd], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                             stderr=subprocess.DEVNULL, text=True, bufsize=1)
        self.procs['status'] = p
        threading.Thread(target=self.read_status, args=(p,), daemon=True).start()

    def read_status(self, p):
        for line in p.stdout:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            self.app.root.after(0, lambda d=d: self.on_status(d))

    def on_status(self, d):
        kind = d.get('type')
        if kind == 'loc':
            self.got_loc = True
            was = self.localized
            self.localized = bool(d.get('localized'))
            if self.localized and not was:
                self.set_step('loc', '● ' + self.t('lokalizálva') + ' (%.2f)' % d.get('score', 0.0))
            elif was and not self.localized:
                self.set_step('loc', '! ' + self.t('elvesztette a helyzetét'))
            pose = d.get('pose')
            text = self.t('lokalizálva') if self.localized else self.t('nincs lokalizálva')
            text += '  (%.2f)' % d.get('score', 0.0)
            if pose:
                text += '  x=%.2f y=%.2f %.0f°' % tuple(pose)
            self.vars['loc'].set(text + '  ' + d.get('msg', ''))
            msg = d.get('msg', '')
            if not self.localized and msg != getattr(self, 'last_loc_msg', '') and (
                    msg.startswith('AMBIGUOUS') or msg.startswith('NO MATCH') or msg.startswith('global search failed')):
                self.log('HIBA – ' + msg)
                short = {'A': 'több hasonló hely – 2D Pose Estimate kell', 'N': 'nincs egyezés – pontosabb 2D Pose Estimate',
                         'g': 'nem találta – 2D Pose Estimate kell'}[msg[0]]
                self.set_step('loc', '! ' + self.t(short), log=False)
            self.last_loc_msg = msg
        elif kind == 'goal':
            self.vars['goal'].set(d.get('status', '') + ('  ' + d['text'] if d.get('text') else ''))
            self.log(self.t('Cél: ') + d.get('status', '') + (' ' + d['text'] if d.get('text') else ''))
        elif kind == 'guard':
            if d.get('text', '') != self.vars['guard'].get():
                self.log(self.t('Akadályfigyelő: ') + d.get('text', ''))
            self.vars['guard'].set(d.get('text', ''))
        elif kind in ('sim', 'info'):
            self.log('nav: ' + d.get('text', '') + '\n')

    def send(self, command):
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
        try:
            master, own_ip = self.master()
        except Exception as ex:
            messagebox.showerror('RViz', str(ex))
            return
        config = NAV_DIR / 'rviz' / 'tron_nav.rviz'
        cmd = ros_env(master, own_ip) + 'exec ' + shlex.join(['rviz', '-d', str(config)])
        self.procs['rviz'] = subprocess.Popen(['bash', '-lc', cmd], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        self.set_step('rviz', '↗ ' + self.t('megnyitva') + time.strftime(' (%H:%M)'))
        self.start_status()

    def global_localize(self):
        if not self.alive('nav'):
            messagebox.showinfo('TRON Control', self.t('Előbb indítsd el a navigációt (②).'))
            return
        self.start_status()
        self.set_step('loc', '… ' + self.t('keresés az egész térképen'))
        if not self.send('global'):
            self.app.root.after(1500, lambda: self.send('global'))

    def enable_motion(self):
        if self.mode.get() == 'sim':
            messagebox.showinfo('TRON Control', self.t('Szimulációban nincs mozgásengedélyezés: a szimulált robot magától követi a parancsokat.'))
            return
        if not self.alive('nav'):
            messagebox.showerror('TRON Control', self.t('Előbb indítsd el a navigációt (②).'))
            return
        if not self.localized:
            messagebox.showerror('TRON Control', self.t('A robot még nincs lokalizálva. Adj meg A pontot RViz-ben (2D Pose Estimate) vagy használd a ④ gombot.'))
            return
        if self.alive('bridge'):
            return
        if not messagebox.askyesno(self.t('Mozgás engedélyezése'), self.t('Biztonsági ellenőrzés — csak akkor igen, ha MINDEGYIK igaz:\n\n• A robot áll, WALK módban van (L1+△).\n• Valaki a távirányítónál van, és tudja a vészféket (két kar benyomása).\n• A robot körül és az útvonalon nincs ember.\n• RViz-ben a piros pontok a térkép falaira esnek (jó a helyzet).\n\nMehet a mozgás engedélyezése?'), icon='warning'):
            return
        place = self.current_place()
        ip = self.app.host()
        self.bridge_log_pos = 0
        self.spawn_logged('bridge', self.app.ssh_args(ip, robot_bridge_command(place.get('fence', 3.0)), tty=True))
        self.vars['motion'].set(self.t('ENGEDÉLYEZVE') + '  (max 0,3 m/s; ' + self.t('kerítés: célonként, cél + 1,5 m, max 8 m') + ')')
        self.set_step('motion', '● ' + self.t('ENGEDÉLYEZVE'))
        self.app.root.after(1000, self.watch_bridge)

    def watch_bridge(self):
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
        for line in data.splitlines():
            if 'FENCE' in line:
                self.log('HIBA – ' + self.t('kerítés: a robot túl messzire ment, mozgás lezárva. Új cél vagy ⑤ újra.'))
                self.set_step('motion', '! ' + self.t('kerítés – lezárva'), log=False)
            elif 'DRIFT' in line:
                self.log('HIBA – ' + self.t('A robot magától gurul (elmászott a nullpont): ÁLLJ, ültesd le, zero kalibráció, állítsd fel újra.'))
                self.set_step('motion', '! ' + self.t('gurul – kalibráld'), log=False)
            elif 'new goal' in line:
                self.log(line.split(' ', 1)[-1])
                if self.step['motion'].get().startswith('!'):
                    self.set_step('motion', '● ' + self.t('ENGEDÉLYEZVE'), log=False)

    def stop_now(self):
        self.send('cancel')
        self.interrupt('bridge', wait=5)
        self.vars['motion'].set(self.t('tiltva'))
        self.log(self.t('ÁLLJ: cél törölve, mozgás tiltva.\n'))
        if self.step['motion'].get().startswith('●'):
            self.set_step('motion', '○ ' + self.t('tiltva (ÁLLJ)'))

    def stop_nav(self):
        self.set_step('stop', '… ' + self.t('leállítás'))
        def work():
            self.send('cancel')
            self.interrupt('bridge', wait=5)
            self.interrupt('nav', wait=20)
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
            self.log(self.t('Roboton visszamaradt navigáció: ') + (out or '').strip().splitlines()[-1]
                     if (out or '').strip() else self.t('Roboton visszamaradt navigáció: nincs'))
        except Exception as ex:
            self.log('HIBA – ' + self.t('a robot ellenőrzése nem sikerült: ') + str(ex))

    def running(self):
        return self.alive('nav') or self.alive('bridge')
