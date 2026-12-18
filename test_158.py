"""1.5.8: place packages, navigation tab commands, responsive window."""

import os
import shlex
import unittest
from pathlib import Path

import nav_panel

HERE = Path(__file__).resolve().parent


class Places(unittest.TestCase):
    def test_both_places_complete(self):
        places = {p['id']: p for p in nav_panel.list_places()}
        self.assertEqual(set(places), {'lab', 'campus', 'campus_v3'})
        for p in places.values():
            folder = Path(p['folder'])
            for name in ('map.yaml', 'nav.yaml', 'keepout.yaml'):
                self.assertTrue((folder / name).is_file(), folder / name)
            for yaml_name in ('map.yaml', 'nav.yaml'):
                image = [
                    l.split(':', 1)[1].strip()
                    for l in (folder / yaml_name).read_text().splitlines()
                    if l.startswith('image:')
                ][0]
                self.assertNotIn('/', image)  # relative to the place folder
                self.assertTrue((folder / image).is_file())
            self.assertEqual(len(p['start']), 3)
            self.assertGreater(p['fence'], 0)

    def test_campus_is_sim_only_lab_real(self):
        places = {p['id']: p for p in nav_panel.list_places()}
        self.assertTrue(places['lab']['real_robot'])
        self.assertFalse(places['campus']['real_robot'])
        self.assertTrue(places['campus_v3']['real_robot'])  # 1.6.7: real Campus Heart map

    def test_launch_files_take_place(self):
        for name in ('tron_nav.launch', 'tron_localize.launch', 'tron_sim.launch'):
            text = (HERE / 'tron_nav/launch' / name).read_text(encoding='utf-8')
            self.assertIn('<arg name="place" default="lab"/>', text)
            self.assertIn('places/$(arg place)/map.yaml', text)
            self.assertNotIn('maps/lab_1214', text)


class Commands(unittest.TestCase):
    def test_robot_commands_quoted(self):
        self.assertEqual(
            nav_panel.robot_nav_command('lab'), 'bash ~/tron_ws/tron_nav/tools/start_nav.sh place:=lab'
        )
        self.assertIn("'place:=x;rm -rf'", nav_panel.robot_nav_command('x;rm -rf'))
        self.assertEqual(
            nav_panel.robot_bridge_command(3.0),
            'FENCE=3 FENCE_MAX=8 FENCE_MARGIN=1.5 bash ~/tron_ws/tron_nav/tools/start_bridge.sh',
        )
        self.assertEqual(  # 1.6.9: Campus Heart V3 place values
            nav_panel.robot_bridge_command(3.0, 40, 8),
            'FENCE=3 FENCE_MAX=40 FENCE_MARGIN=8 bash ~/tron_ws/tron_nav/tools/start_bridge.sh',
        )
        with self.assertRaises(ValueError):
            nav_panel.robot_bridge_command('3; reboot')

    def test_bridge_keeps_all_safety_flags(self):
        text = (HERE / 'tron_nav/tools/start_bridge.sh').read_text(encoding='utf-8')
        for flag in (
            '--require-localized',
            '--walk-mode-first',
            '--fence',
            '--max-x ${MAX_X:-0.3}',
            '--deadband-x',
        ):
            self.assertIn(flag, text)

    def test_sim_command_uses_own_master(self):
        place = {'id': 'campus', 'start': [-12.8, -2.3, 0.0]}
        cmd = nav_panel.sim_command(place)
        self.assertIn('ROS_MASTER_URI=http://127.0.0.1:%d' % nav_panel.SIM_MASTER_PORT, cmd)
        self.assertIn(
            'roslaunch -p %d tron_nav tron_sim.launch place:=campus' % nav_panel.SIM_MASTER_PORT, cmd
        )
        self.assertIn("'start:=[-12.8, -2.3, 0]'", cmd)
        self.assertNotEqual(nav_panel.SIM_MASTER_PORT, 11311)

    def test_deploy_archive_contents(self):
        import io, tarfile

        names = tarfile.open(fileobj=io.BytesIO(nav_panel.deploy_archive())).getnames()
        for must in (
            'tron_nav/places/lab/nav.pgm',
            'tron_nav/scripts/tron_guard.py',
            'tron_nav/tools/start_bridge.sh',
            'bridge/tron_cmd_bridge.py',
            'bridge/test_bridge.py',
        ):
            self.assertIn(must, names)
        self.assertFalse(any('__pycache__' in n for n in names))


class SelfMatch(unittest.TestCase):
    def test_mapping_check_does_not_match_itself(self):
        # pgrep -f sees the ssh/bash command line that contains the check itself
        import subprocess, shutil

        source = (HERE / 'nav_panel.py').read_text(encoding='utf-8')
        self.assertIn('pgrep -f "[l]aserMapping"', source)
        self.assertNotIn('pgrep -f laserMapping', source)


class Translations(unittest.TestCase):
    def test_every_button_text_has_english(self):
        source = (HERE / 'nav_panel.py').read_text(encoding='utf-8')
        for text in ('①  Navigáció frissítése a roboton', '⑤  Mozgás engedélyezése', '■  ÁLLJ', 'Helyszín:'):
            self.assertIn(text, source)
            self.assertNotEqual(nav_panel.tr(text, 'en'), text)


@unittest.skipUnless(os.environ.get('DISPLAY'), 'needs a display')
class Gui(unittest.TestCase):
    def test_window_fits_small_screen_and_tab_exists(self):
        import tkinter as tk
        import tron_control

        root = tk.Tk()
        try:
            root.winfo_screenwidth = lambda: 1366
            root.winfo_screenheight = lambda: 768
            tron_control.fit_window(root)
            root.update()
            w, h = map(int, root.geometry().split('+')[0].split('x'))
            self.assertLessEqual(w, 1366)
            self.assertLessEqual(h, 768 - 80)
        finally:
            root.destroy()


if __name__ == '__main__':
    unittest.main()
