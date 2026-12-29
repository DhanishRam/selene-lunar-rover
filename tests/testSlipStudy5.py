"""Audit the frozen model, scorecards, calibration and whole-drive splits."""
import csv
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from tools import slipstudy5 as study

ARCHIVE = Path(__file__).resolve().parents[1] / 'documentation/evidence/v5'


def rows(name):
    with (ARCHIVE / name).open(newline='') as file:
        return list(csv.DictReader(file))


def read_counts(row, method):
    return [int(row[method+'_'+key]) for key in ('tp', 'fp', 'fn', 'tn')]


def f1(totals):
    tp, fp, fn, _ = totals.T
    return 2*tp/np.maximum(1, 2*tp+fp+fn)


class WheelSpin(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = json.loads((ARCHIVE/'slipstudy.json').read_text())
        cls.predictions = rows('slipstudy-predictions.csv')
        cls.primary = rows('slipstudy.csv')
        cls.followup = rows('slipstudy-rules.csv')

    def test_contact_threshold_and_motion_gate(self):
        slip = np.zeros((40, 6))
        rim = np.full_like(slip, .5)
        slip[:4] = .5           # 24 contacts at 0.5 average exactly 0.2
        slip[10:20] = -1.       # braking
        slip[20:30] = 1.
        rim[20:30] = .05        # too slow
        slip[30:, 0] = 1.       # only one wheel out of six
        np.testing.assert_array_equal(study.labels(slip, rim), [True, False, False, False])

    def test_features_are_causal_and_ignore_incomplete_windows(self):
        obs, _ = study.drive(51000)
        entire = study.features(obs)
        np.testing.assert_array_equal(study.features(obs[:129]), entire[:12])
        changed = obs.copy()
        changed[120:, :4] += .4
        np.testing.assert_array_equal(study.features(changed)[:12], entire[:12])
        self.assertEqual(study.features(obs[:9]).shape, (0, len(study.FEATURES)))
        bad = obs.copy()
        bad[2, 4:] = (0, .1)
        with self.assertRaises(ValueError):
            study.features(bad)
        with self.assertRaises(ValueError):
            study.features(np.full((20, 6), np.nan))

    def test_logistic_fit_and_validation_tie_break(self):
        x = np.zeros((40, len(study.FEATURES)))
        x[:, 0] = np.arange(40)
        labels = x[:, 0] >= 20
        model = study.fit(x, labels)
        proba = study.predict(model, x)
        self.assertTrue(np.all(np.diff(proba) > 0))
        np.testing.assert_array_equal(proba >= .5, labels)
        self.assertEqual(study.threshold(np.array([True, False]), np.array([.71, .21])), .71)
        with self.assertRaises(ValueError):
            study.fit(x, np.zeros(40, dtype=bool))
        with self.assertRaises(ValueError):
            study.predict(dict(model, features=model['features'][::-1]), x)

    def test_splits_are_disjoint_and_complete(self):
        seen = set()
        for groups, report in [(study.SPLITS, self.report), (study.FOLLOWUP, self.report['followup'])]:
            for name, seeds in groups.items():
                self.assertEqual([seeds.start, seeds.stop-1], report['splits'][name])
                self.assertTrue(seen.isdisjoint(seeds))
                seen.update(seeds)
        self.assertEqual(len(seen), 288)
        for groups, table in [(study.SPLITS, self.primary), (study.FOLLOWUP, self.followup)]:
            expected = [(name, seed) for name in ('nominal','shifted') for seed in groups[name]]
            self.assertEqual([(r['split'], int(r['seed'])) for r in table], expected)

    def test_confusion_and_paired_bootstrap(self):
        for table, report, methods, seed in [
            (self.primary, self.report, study.METHODS, 55000),
            (self.followup, self.report['followup'], (*study.RULES, 'logistic'), 58000)
        ]:
            rng = np.random.default_rng(seed)
            for name in ('nominal', 'shifted'):
                matrix = np.array([[read_counts(r, method) for method in methods]
                                   for r in table if r['split'] == name])
                self.assertEqual(matrix.shape, (48, len(methods), 4))
                self.assertTrue((matrix >= 0).all())
                self.assertTrue((matrix.sum(axis=2) == 30).all())
                truth = matrix[:, :, 0] + matrix[:, :, 2]
                self.assertTrue((truth == truth[:, :1]).all())
                totals = matrix.sum(axis=0)
                for method, (tp, fp, fn, tn) in zip(methods, totals):
                    stats = report[name]['methods'][method]
                    self.assertEqual([stats[k] for k in study.COUNTS], [tp, fp, fn, tn])
                    self.assertAlmostEqual(stats['precision'], tp/(tp+fp))
                    self.assertAlmostEqual(stats['recall'], tp/(tp+fn))
                    self.assertAlmostEqual(stats['f1'], 2*tp/(2*tp+fp+fn))
                idx = rng.integers(48, size=(5000, 48))
                a = matrix[:, -1][idx].sum(axis=1)
                b = matrix[:, 0][idx].sum(axis=1)
                delta = report[name]['logistic_minus_'+methods[0]]
                self.assertAlmostEqual(delta['difference'], f1(totals[-1])-f1(totals[0]))
                np.testing.assert_allclose(delta['ci95'], np.percentile(f1(a)-f1(b), [2.5, 97.5]))

    def test_probabilities_and_reliability(self):
        expected = [(int(r['seed']), tick) for r in self.primary for tick in range(10, 301, 10)]
        self.assertEqual([(int(r['seed']), int(r['end_tick'])) for r in self.predictions], expected)
        p = np.array([float(r['probability']) for r in self.predictions]).reshape(96, 30)
        y = np.array([int(r['positive']) for r in self.predictions]).reshape(96, 30)
        self.assertTrue(((p >= 0) & (p <= 1)).all())
        self.assertTrue(((y == 0) | (y == 1)).all())
        for row, probability, label in zip(self.primary, p, y):
            alert = probability >= self.report['model']['threshold']
            counts = [np.sum((label == x) & (alert == a)) for a in (1, 0) for x in (1, 0)]
            self.assertEqual(read_counts(row, 'logistic'), counts)
        for name, subset in [('nominal', slice(48)), ('shifted', slice(48, 96))]:
            calibration = self.report[name]['calibration']
            prob, truth = p[subset], y[subset]
            self.assertAlmostEqual(calibration['brier'], np.mean((prob-truth)**2))
            for i, item in enumerate(calibration['bins']):
                selected = (prob >= i/5) & (prob < (i+1)/5 if i < 4 else prob <= 1)
                self.assertEqual(item['n'], int(selected.sum()))
                if selected.any():
                    self.assertAlmostEqual(item['predicted'], prob[selected].mean())
                    self.assertAlmostEqual(item['observed'], truth[selected].mean())

    def test_replay_one_drive_per_test_population(self):
        model = self.report['model']
        cut = self.report['followup']['thresholds']
        with tempfile.TemporaryDirectory() as temp:
            fn = study.nav5.detector(temp)
            for table in (self.primary, self.followup):
                for row in (table[0], table[48]):
                    seed = int(row['seed'])
                    obs, truth = study.drive(seed, shifted=row['split'] == 'shifted')
                    features = study.features(obs)
                    p = study.predict(model, features)
                    decisions = dict(logistic=p >= model['threshold'])
                    if table is self.primary:
                        archived = [float(r['probability']) for r in self.predictions
                                    if int(r['seed']) == seed]
                        np.testing.assert_allclose(p, archived, atol=1e-8)
                        decisions.update(zip(study.nav5.METHODS, study.portable(fn, obs).T))
                    else:
                        for rule, threshold in cut.items():
                            decisions[rule] = features[:, study.FEATURES.index(rule)] >= threshold
                    for name, pred in decisions.items():
                        np.testing.assert_array_equal(study.counts(truth, pred), read_counts(row, name))


if __name__ == '__main__':
    unittest.main()
