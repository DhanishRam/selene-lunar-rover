"""Tests for the cost versus speed experiment, independent of MATLAB."""
import csv
import json
import tempfile
import unittest

from tools import factorial5 as study
from tools import nav5


class Factorial(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with (study.EVIDENCE / 'factorial.csv').open(newline='') as f:
            cls.rows = list(csv.DictReader(f))

    def test_rescore_and_endpoints(self):
        result = study.analyse(self.rows)
        self.assertEqual(result, json.loads((study.EVIDENCE / 'factorial.json').read_text()))
        self.assertEqual((result['maps'], result['routable'], result['different_paths'],
                          result['common_arrivals']), (200, 189, 187, 188))
        self.assertEqual(result['outcomes']['D'], {'arrived': 188, 'deadline': 1, 'no-launch': 11})
        self.assertEqual(result['arrival_percentage_points']['D-A'][0], -.5)

    def test_assignment_integrity(self):
        for missing, duplicate in [(self.rows[1:], []), (self.rows, [self.rows[0]])]:
            with self.assertRaises(ValueError):
                study.analyse(missing + duplicate)
        for field, bad in [('cap', 1), ('path_sha256', 'changed'), ('clearance_m', 0),
                           ('Wh', 'nan'), ('goal_m', 1.01), ('seconds', 0)]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                study.analyse([{**self.rows[0], field: bad}, *self.rows[1:]])

    def test_rebuild_all_paths(self):
        by_seed = {}
        for row in self.rows:
            seed = int(row['seed'])
            if seed not in by_seed:
                by_seed[seed] = study.routes(nav5.synthetic(seed))
            self.assertEqual(row['path_sha256'], by_seed[seed][row['cost']])

    def test_signed_contrasts_include_interaction(self):
        # On both maps route adds 2, cap adds 3 and using both adds another 4.
        e = study.contrasts([[0, 3, 2, 9], [40, 43, 42, 49]])
        self.assertEqual(e['route'], [4]*3)
        self.assertEqual(e['cap'], [5]*3)
        self.assertEqual(e['interaction'], [4]*3)
        self.assertEqual(e['D-A'], [9]*3)

    def test_replay_deadline_and_previous_policy(self):
        seed = 15050
        world = nav5.synthetic(seed)
        with tempfile.TemporaryDirectory() as tmp:
            detector = nav5.detector(tmp)
            for cell, (cost, cap) in study.CELLS.items():
                args = (world, 'synthetic', seed, seed, cost, detector)
                actual = nav5.run(*args, grade_cap=cap)
                expected = next(r for r in self.rows if int(r['seed']) == seed and r['cell'] == cell)
                self.assertEqual(actual['outcome'], expected['outcome'])
                self.assertAlmostEqual(actual['Wh'], float(expected['Wh']), places=9)
                if cell in 'AD':
                    old = nav5.run(*args)
                    self.assertEqual([old[k] for k in study.FIELDS], [actual[k] for k in study.FIELDS])
            with self.assertRaises(ValueError):
                nav5.run(*args, grade_cap='false')
