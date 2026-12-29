"""Boundary tests for the evidence reader. Run with python3 tools/test_audit.py."""
import csv
import tempfile
import unittest
from pathlib import Path

from audit_v4 import BASE, load


class EvidenceTests(unittest.TestCase):
    def setUp(self):
        stage = tempfile.TemporaryDirectory()
        self.addCleanup(stage.cleanup)
        self.folder = Path(stage.name)
        self.file = self.folder / 'regression-v4.csv'
        with (BASE / self.file.name).open(encoding='utf-8', newline='') as stream:
            self.rows = list(csv.DictReader(stream))

    def read(self):
        with self.file.open('w', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=self.rows[0].keys())
            writer.writeheader()
            writer.writerows(self.rows)
        return load(self.folder, 'regression', 4)

    def test_complete_export(self):
        self.assertEqual(len(self.read()), 144)

    def test_missing(self):
        self.rows.pop()
        self.assertRaises(ValueError, self.read)

    def test_duplicate(self):
        self.rows[-1] = self.rows[0]
        self.assertRaises(ValueError, self.read)

    def test_false_success(self):
        for column, value in [('usedWh', .68), ('wheelResidual', .01),
                              ('goalError', 1.01), ('minGap', 0), ('rmse', 'NaN'),
                              ('belowBufferS', 1), ('repairs', -1)]:
            with self.subTest(column=column):
                before = self.rows[0][column]
                self.rows[0][column] = value
                self.assertRaises(ValueError, self.read)
                self.rows[0][column] = before


if __name__ == "__main__":
    unittest.main()
