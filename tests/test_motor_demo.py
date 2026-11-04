import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('motor_demo', Path(__file__).resolve().parents[1] / 'thermal_cam/tip_servo_demo.py')
demo = importlib.util.module_from_spec(spec)
spec.loader.exec_module(demo)

class MotorDemoTests(unittest.TestCase):
    def target(self):
        return dict(source='real', state='BENCH', bench_joint='both', stop_input_ok=True,
                    detection='valid', u=15.5, v=11.5)

    def test_horizontal_mapping(self):
        self.assertEqual([demo.pulse_for(u) for u in (0, 15.5, 31)], [2500, 1500, 500])

    def test_valid_pair(self):
        self.assertTrue(demo.usable(self.target(), .1))

    def test_rejections(self):
        for key, value in [('source', 'sim'), ('state', 'FAULT'), ('stop_input_ok', False),
                           ('bench_joint', 'shoulder'), ('detection', 'ambiguous'),
                           ('detection', 'no_target'), ('detection', 'too_large'),
                           ('u', float('nan')), ('v', float('nan')), ('v', 24)]:
            with self.subTest(key=key, value=value):
                d = self.target(); d[key] = value
                self.assertFalse(demo.usable(d, .1))
        self.assertFalse(demo.usable(self.target(), .3))

if __name__ == '__main__':
    unittest.main()
