"""Directed v80 single-turn input and trajectory handover tests (offline only)."""
import unittest

from reference78_model import Reference78


class AngleInputTests(unittest.TestCase):
    def setUp(self):
        self.ref = Reference78()
        self.x_q8 = 0

    def step(self, **events):
        return self.ref.step(3, self.x_q8, done=False, **events)

    def send(self, text):
        for ch in text:
            self.step(rx_byte=ch)

    def check_target(self, degrees):
        counts = 3 * (degrees if degrees <= 180 else degrees - 360)
        self.assertEqual(self.ref.ext_mode, 1)
        self.assertEqual(self.ref.pos_target, counts)
        self.assertEqual(self.ref.output(), counts * 16)

    def test_absolute_angles_and_valid_alias(self):
        for d in range(361):
            self.send(f'@{d:03}\r\n')
            self.check_target(d % 360)

    def test_rejected_lines_do_not_change_target_or_task(self):
        self.send('@237\n')
        for malformed in ('@\n', '@23\r', '@1111\n', '@361\n', '@999\n',
                          '@-01\n', '@0 1\n', '@\x0000\n', '@sxnaptdc\n'):
            self.send(malformed)
            self.check_target(237)
        self.send('@\x00@007\n')
        self.check_target(7)

    def test_all_board_jogs_and_uart_presets(self):
        self.step(sw3=True)
        self.check_target(0)
        for d in range(1, 361):
            self.step(sw3=True)
            self.check_target(d % 360)
        self.send('a')
        self.check_target(350)
        self.send('d')
        self.check_target(0)
        for key, d in ((13, 320), (14, 340), (15, 20), (16, 40)):
            self.step(kp_ev=1 << (key-1))
            self.check_target(d)
        self.step(kp_ev=1 << 6)
        self.check_target(0)
        self.step(kp_ev=1 << 5)
        self.check_target(350)
        self.step(kp_ev=1 << 7)
        self.check_target(0)

    def test_all_wave_transfers_use_measured_position(self):
        for mode in range(5):
            for wave in range(4):
                self.send('@180\n')
                for x in (-539*256+1, 539*256-1, 303):
                    self.ref.step(mode, x)
                    self.assertEqual((self.ref.ref1, self.ref.ref2, self.ref.plan_v), (x, x, 0))
                    self.check_target(180)
                self.step(kp_ev=1 << (8+wave))
                self.assertEqual(self.ref.output(), 303 >> 4)
                self.ref.step(3, 303)
                self.assertEqual(self.ref.phase, 0)
                self.assertEqual(self.ref.output(), 303 >> 4)

if __name__ == '__main__':
    unittest.main(verbosity=2)
