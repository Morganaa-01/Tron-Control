"""1.6.5: clean-up release. Code is documented; behaviour, safety limits and UI texts are unchanged.

These tests guard the parts of the clean-up that can be checked automatically:
  * the version number is the same everywhere,
  * every module, class and function of the product code has a docstring,
  * the safety limits that the comments describe are still the real values.
"""

import ast
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent

# Product code (tests excluded): every def / class here must explain itself.
DOCUMENTED = [
    'tron_control.py',
    'nav_panel.py',
    'campus_nav.py',
    'local_tools.py',
    'map_from_pcd.py',
    'make_campus_map.py',
    'clock_sync.py',
    'robot_probe.py',
    'walker.py',
    'bridge/tron_cmd_bridge.py',
    'bridge/livox_live_view.py',
] + sorted(str(p.relative_to(HERE)) for p in (HERE / 'tron_nav').rglob('*.py'))


class Version(unittest.TestCase):
    def test_version_everywhere(self):
        self.assertIn('<version>1.6.5</version>', (HERE / 'package.xml').read_text(encoding='utf-8'))
        install = (HERE / 'install.sh').read_text(encoding='utf-8')
        self.assertIn('tron-control-1.6.5', install)
        self.assertIn('StartupWMClass=TronControl165', install)
        app = (HERE / 'tron_control.py').read_text(encoding='utf-8')
        self.assertIn("APP_VERSION = '1.6.5'", app)
        self.assertIn("className='TronControl165'", app)


class Documented(unittest.TestCase):
    def test_every_module_class_and_function_has_a_docstring(self):
        missing = []
        for name in DOCUMENTED:
            tree = ast.parse((HERE / name).read_text(encoding='utf-8'))
            if not ast.get_docstring(tree):
                missing.append(name)
            for node in ast.walk(tree):
                if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                    if not ast.get_docstring(node):
                        missing.append('%s: %s (line %d)' % (name, node.name, node.lineno))
        self.assertEqual(missing, [])


class SafetyLimitsUnchanged(unittest.TestCase):
    """The comments explain these numbers; a clean-up must never change them."""

    def test_bridge_defaults_and_ceilings(self):
        src = (HERE / 'bridge/tron_cmd_bridge.py').read_text(encoding='utf-8')
        for text in (
            "default=0.2, help='m/s, hard ceiling 0.5'",
            "default=0.5, help='rad/s, hard ceiling 1.0'",
            "default=0.3, help='watchdog seconds'",
            'args.max_x = min(abs(args.max_x), 0.5)',
            'args.max_z = min(abs(args.max_z), 1.0)',
            'args.timeout = min(max(args.timeout, 0.1), 1.0)',
            'args.fence_max = min(max(args.fence_max, args.fence), 15.0)',
            'STATUS_MAX_AGE = 1.0',
            'FOREIGN_SPEED = 0.40',
        ):
            self.assertIn(text, src)

    def test_navigation_start_script(self):
        src = (HERE / 'tron_nav/tools/start_bridge.sh').read_text(encoding='utf-8')
        self.assertIn('--max-x ${MAX_X:-0.3}', src)
        self.assertIn(
            '--fence ${FENCE:-3} --fence-per-goal --fence-max ${FENCE_MAX:-8} --require-localized', src
        )


if __name__ == '__main__':
    unittest.main()
