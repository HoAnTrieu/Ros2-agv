import csv
import io
import unittest

from control_core import HoldController, CaptureRun, speed_command
from offline_calibration import wheel_calibration, fit_run


class SplitToolsTests(unittest.TestCase):
    def test_arm_keepalive_survives_idle_and_stops_after_disarm(self):
        c = HoldController()
        c.arm(0)
        self.assertEqual(c.tick(100), 'PING')
        self.assertEqual(c.tick(200), 'PING')
        self.assertEqual(c.press('FWD', 220), 'MAN,vector=FWD')
        self.assertEqual(c.tick(320), 'MAN,vector=FWD')
        self.assertEqual(c.release(), 'STOP')
        self.assertEqual(c.tick(420), 'PING')
        c.disconnect()
        self.assertIsNone(c.tick(520))

    def test_speed_matches_firmware_range(self):
        self.assertEqual(speed_command('30'), 'SPEED,pct=30')
        for invalid in ('0', '19', '101', '30.5', 'abc'):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                speed_command(invalid)

    def test_hold_stop_requires_new_press(self):
        c = HoldController()
        self.assertIsNone(c.press('FWD', 0))
        c.arm()
        self.assertEqual(c.press('FWD', 0), 'MAN,vector=FWD')
        self.assertEqual(c.tick(100), 'MAN,vector=FWD')
        self.assertEqual(c.stop(), 'STOP')
        self.assertEqual(c.tick(200), 'PING')
        self.assertEqual(c.press('BACK', 250), 'MAN,vector=BACK')
        self.assertEqual(c.release(), 'STOP')
        self.assertEqual(c.tick(350), 'PING')
        c.disconnect()
        self.assertIsNone(c.press('FWD', 400))

    def test_capture_csv_only_valid_run(self):
        run = CaptureRun()
        run.start('forward', 'tile')
        run.add({'esp_timestamp': 1, 'FL': 0, 'FR': 0, 'RR': 0, 'RL': 0})
        run.add({'esp_timestamp': 2, 'FL': 5, 'FR': -5, 'RR': -5, 'RL': 5})
        with self.assertRaises(ValueError):
            run.add({'esp_timestamp': 2, 'FL': 6, 'FR': -6, 'RR': -6, 'RL': 6})
        run.finish()
        buffer = io.StringIO()
        run.write_csv(buffer)
        rows = list(csv.DictReader(io.StringIO(buffer.getvalue())))
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[-1]['FL'], '5')
        self.assertEqual(rows[-1]['mode'], 'forward')

    def test_calibration_converts_signed_counts_before_fit(self):
        cpr, signs = wheel_calibration({'FL': 9223, 'FR': -9239, 'RR': -9210, 'RL': 9226}, {'FL': -9238, 'FR': 9241, 'RR': 9264, 'RL': -9235}, 7)
        self.assertEqual(signs, {'FL': 1, 'FR': -1, 'RR': -1, 'RL': 1})
        self.assertAlmostEqual(cpr['FL'], 1318.642857, places=4)
        result = fit_run({'FL': 5124, 'FR': -5093, 'RR': -5212, 'RL': 5198}, 1000, 'forward', 80, 160, 190, cpr, signs)
        self.assertAlmostEqual(result['scale'], 1.0, delta=0.1)
        with self.assertRaises(ValueError):
            fit_run({'FL': 1, 'FR': 1, 'RR': 1, 'RL': 1}, 1000, 'forward', 80, 160, 190, {**cpr, 'FL': 0}, signs)


if __name__ == '__main__':
    unittest.main()
