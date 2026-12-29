import csv
import json
import unittest
import numpy as np
from tools import spin5


class SpinParity(unittest.TestCase):
    def test_frozen_coefficients(self):
        self.assertEqual(spin5.header(spin5.model()),spin5.HEADER.read_text())
        reversed_fit = spin5.model()
        reversed_fit['features'].reverse()
        with self.assertRaises(ValueError):
            spin5.header(reversed_fit)

    def test_cxx_fixture_from_python(self):
        data = np.loadtxt(spin5.FIXTURE,delimiter=',',skiprows=1)
        self.assertEqual(data.shape,(600,10))
        model = spin5.model()
        for seed in (61001,62001):
            drive = data[data[:,0] == seed]
            np.testing.assert_array_equal(drive[:,1], np.arange(1,301))
            x = spin5.study.features(drive[:,2:8])
            p = spin5.study.predict(model,x)
            np.testing.assert_allclose(drive[9::10,8],p,rtol=0,atol=1e-12)
            np.testing.assert_array_equal(drive[9::10,9],p >= model['threshold'])
            self.assertTrue((drive[drive[:,1]%10 != 0,8:] == -1).all())

    def test_all_decisions_accounted_for(self):
        result = json.loads((spin5.ARCHIVE/'spin-parity.json').read_text())
        with (spin5.ARCHIVE/'slipstudy-predictions.csv').open() as stream:
            predictions = list(csv.DictReader(stream))
        cut = spin5.model()['threshold']
        self.assertEqual(result['drives'],len({p['seed'] for p in predictions}))
        self.assertEqual(result['decisions'],len(predictions))
        self.assertEqual(result['alerts'],sum(float(p['probability'])>=cut for p in predictions))
        self.assertLess(result['max_abs_error'],1e-10)
