"""Recompute the frozen slip display and Brier scores from per-drive counts."""
import csv
import itertools
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / 'documentation/evidence/v5'
FIT = range(12001, 12013)
CHECK = range(12101, 12107)


def read(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


class SlipDisplay(unittest.TestCase):
    def test_fit_and_independent_score(self):
        rows = read(DATA / 'slip-windows.csv')
        expected = set(itertools.product([*FIT, *CHECK], ['rule', 'tree'],
                                         ['nominal', 'slip'], [0, 1]))
        for r in rows:
            for k in ['seed', 'alert', 'windows', 'positive']:
                r[k] = int(r[k])
            expected.remove((r['seed'], r['detector'], r['condition'], r['alert']))
            self.assertEqual(r['split'], 'fit' if r['seed'] in FIT else 'check')
            self.assertTrue(0 <= r['positive'] <= r['windows'])
        self.assertFalse(expected)

        model = read(ROOT / 'models/v5/slip-calibration.csv')
        scores = read(DATA / 'slip-check.csv')
        self.assertEqual([(m['detector'], int(m['alert'])) for m in model],
                         list(itertools.product(['rule', 'tree'], [0, 1])))
        self.assertEqual([s['detector'] for s in scores], ['rule', 'tree'])
        for score in scores:
            d = score['detector']
            train = [r for r in rows if r['seed'] in FIT and r['detector'] == d]
            test = [r for r in rows if r['seed'] in CHECK and r['detector'] == d]
            rates = []
            for bin_row in (m for m in model if m['detector'] == d):
                subset = [r for r in train if r['alert'] == int(bin_row['alert'])]
                n = sum(r['windows'] for r in subset)
                k = sum(r['positive'] for r in subset)
                maps = len({r['seed'] for r in subset if r['windows']})
                self.assertTrue(n >= 50 and maps >= 4)
                self.assertEqual((n, k, maps), tuple(int(bin_row[f])
                                 for f in ['windows', 'positive', 'maps']))
                rates.append((k + .5) / (n + 1))
            for name in ['windows', 'positive']:
                self.assertEqual(int(score[name]), sum(r[name] for r in test))
            base = ((sum(r['positive'] for r in train) + .5) /
                    (sum(r['windows'] for r in train) + 1))
            for key, values in [('brierDisplay', rates), ('brierBase', [base, base]),
                                ('brierBinary', [0, 1])]:
                error = 0
                for r in test:
                    p = values[r['alert']]
                    error += r['positive'] * (1 - p)**2 + (r['windows'] - r['positive']) * p**2
                self.assertAlmostEqual(error / int(score['windows']), float(score[key]), places=12)


if __name__ == '__main__':
    unittest.main()
