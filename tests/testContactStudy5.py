"""Check the planar replay against physical invariants and the frozen sweep."""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from tools import contactstudy5 as c


class ServoOnly(c.Rover):
    """The bench leaves the velocity servo active without a parking brake."""
    def park(self, dt):
        return False


class ContactStudy(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows, cls.summary = c.study()

    def test_straight_restriction_matches_scalar_rover(self):
        dt = .001
        metrics, _ = c.integrate(c.TARGETS, np.zeros(10), .64, c.ROLLING, dt)
        for i, speed in enumerate(c.TARGETS):
            p = ServoOnly()
            peak = 0.
            for _ in range(800):
                p.tick(speed*c.R, 0., dt)
                peak = max(peak, abs(p.speed))
            x0 = p.path
            for _ in range(1600):
                p.tick(0., 0., dt)
                peak = max(peak, abs(p.speed))
            self.assertFalse(p.stop)
            expected = (p.x, p.y, peak, p.path-x0, p.motor_j, abs(p.speed))
            np.testing.assert_allclose([metrics[k][i] for k in c.FIELDS], expected,
                                       atol=1e-10, rtol=0)

    def test_no_traction_no_translation(self):
        metrics, _ = c.integrate([0., 3.], [0., .25], 0., 0.)
        self.assertGreater(metrics['positiveWorkJ'][1], 0.)
        for field in c.FIELDS:
            self.assertEqual(metrics[field][0], 0.)
            if field != 'positiveWorkJ':
                self.assertEqual(metrics[field][1], 0.)

    def test_mirror_steering(self):
        for i in range(0, len(self.rows), 5):
            for offset in (1, 3):
                left, right = self.rows[i+offset:i+offset+2]
                self.assertGreater(left['planar_yM'], 0.)
                for field in c.FIELDS:
                    sign = -1 if field == 'yM' else 1
                    self.assertAlmostEqual(left['planar_'+field], sign*right['planar_'+field],
                                           delta=1e-10)

    def test_sweep_and_summary_reproduce(self):
        with (c.ARCHIVE/'contactstudy.csv').open(newline='') as stream:
            frozen = list(csv.DictReader(stream))
        self.assertEqual(len(frozen), 250)
        self.assertEqual(len(self.rows), len(frozen))
        for a, b in zip(self.rows, frozen):
            self.assertEqual(a.keys(), b.keys())
            self.assertEqual(a['profile'], b['profile'])
            for key in a.keys() - {'profile'}:
                self.assertAlmostEqual(float(a[key]), float(b[key]), delta=1e-9)
        def check(actual, expected):
            if isinstance(expected, dict):
                self.assertEqual(actual.keys(), expected.keys())
                for key in expected:
                    check(actual[key], expected[key])
            else:
                self.assertAlmostEqual(float(actual), expected, delta=1e-9)
        check(self.summary, json.loads((c.ARCHIVE/'contactstudy.json').read_text()))

    def test_step_refinement_and_unsmoothed_errors(self):
        disk = self.summary['profiles']['disk_filter']
        self.assertLess(disk['max_step_change']['brakingTravelM'], 5e-5)
        self.assertLess(disk['max_step_change']['xM'], 5e-5)
        for key in ('xM', 'brakingTravelM'):
            deltas = [a['error_'+key] for a in self.rows if a['profile'] == 'disk_filter']
            self.assertEqual(len(deltas), 50)
            self.assertAlmostEqual(sum(map(abs, deltas))/50, disk['errors'][key]['mae'])
            self.assertLess(max(map(abs, deltas)), .003)

    def test_torque_balance_detects_missing_motor(self):
        _, trace = c.read_reference(c.ARCHIVE)
        lag = self.summary['disk']['actuator_s']
        check = c.impulse_check(trace, lag)
        self.assertLess(check['filtered_mps']['rmse'], 5e-5)
        self.assertLess(check['filtered_mps']['rmse'], check['unfiltered_mps']['rmse'])
        trace['tau_1'] = 0.
        mismatch = c.impulse_check(trace, lag)
        self.assertGreater(mismatch['filtered_mps']['rmse'], .01)

    def test_reject_duplicate_commands_and_invalid_step(self):
        with TemporaryDirectory() as directory:
            folder = Path(directory)
            lines = (c.ARCHIVE/'simscape.csv').read_text().splitlines()
            lines[2] = lines[1]
            (folder/'simscape.csv').write_text('\n'.join(lines))
            with self.assertRaisesRegex(ValueError, 'command matrix'):
                c.read_reference(folder)
        for dt in (0., .0007, np.nan):
            with self.assertRaises(ValueError):
                c.integrate([1.], [0.], .3, 0., dt)


if __name__ == '__main__':
    unittest.main()
