"""1.6.4: every 1.6.3 text (mode switch, pop-ups) in Hungarian AND English; pop-ups show both."""

import unittest
from pathlib import Path

import nav_panel

HERE = Path(__file__).resolve().parent


class Bilingual(unittest.TestCase):
    def test_every_notice_in_english(self):
        for kind in nav_panel.NOTICES:
            hu = nav_panel.notice(kind, 'hu', s=9, p=22, msg='x')
            en = nav_panel.notice(kind, 'en', s=9, p=22, msg='x')
            self.assertNotEqual(hu[1], en[1], kind)
            self.assertNotEqual(hu[2], en[2], kind)
            self.assertNotIn('%(', en[2])
        self.assertIn('22%', nav_panel.notice('battery_low', 'en', p=22)[2])
        self.assertIn('9 seconds', nav_panel.notice('stuck', 'en', s=9)[2])

    def test_mode_switch_texts_in_english(self):
        for text in (
            'Navigációs mód:',
            'Normál (min. 10 cm hely)',
            'Szűk (folyosó, szlalom: min. 8 cm hely, lassabb fordulás)',
            'Hangjelzés',
            'Normál',
            'Szűk',
            ' mód aktív',
            'Navigációs mód aktív: ',
            'Navigációs mód: ',
            ' (min. 8 cm hely, lassabb fordulás)',
            ' (min. 10 cm hely)',
            ' – a következő indításkor',
            'Értesítés: ',
        ):
            self.assertIn(text, nav_panel.TEXTS_EN, text)
            src = (HERE / 'nav_panel.py').read_text(encoding='utf-8')
            self.assertIn(repr(text)[1:-1], src)

    def test_popup_gets_the_other_language(self):
        src = (HERE / 'nav_panel.py').read_text(encoding='utf-8')
        self.assertIn("other=(title2, text2)", src)


class Version(unittest.TestCase):
    def test_version_everywhere(self):
        self.assertIn('<version>1.6.4</version>', (HERE / 'package.xml').read_text(encoding='utf-8'))
        self.assertIn('tron-control-1.6.4', (HERE / 'install.sh').read_text(encoding='utf-8'))
        self.assertIn("APP_VERSION = '1.6.4'", (HERE / 'tron_control.py').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
