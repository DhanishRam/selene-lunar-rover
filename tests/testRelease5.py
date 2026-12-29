"""Verify the distributed evidence without accessing MATLAB or a network."""
import csv
from pathlib import Path
import math
import sqlite3
import unittest
import zipfile

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / 'documentation' / 'evidence' / 'v5'


def rows(filename):
    with (ARCHIVE / filename).open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


class Evidence(unittest.TestCase):
    def test_installed_products_and_desktop(self):
        inventory = {r['products']: r for r in rows('inventory.csv')}
        for tool in ('MATLAB', 'Simulink', 'Simscape', 'Simscape Multibody', 'ROS Toolbox'):
            self.assertEqual(inventory[tool]['installed'], '1')
            self.assertEqual(inventory[tool]['entitled'], '1')
        baseline = rows('baseline.csv')
        self.assertEqual((len(baseline), sum(int(r['passed']) for r in baseline)), (88, 88))
        for suite in ('terrain','drive','plant','detector','simulink','multibody','dds','dashboard','guard','controls'):
            r, = rows('check-' + suite + '.csv')
            self.assertEqual((r['suite'],r['passed']), (suite, '1'))

    def test_profiles_have_identical_lunar_assignments_and_rejections(self):
        expected = {(s, str(k)) for s in ('Site01','Site04','Site20','Site23') for k in range(1,26)}
        parked = []
        for name in ('lunar','contact'):
            records = rows('matlab-' + name + '.csv')
            self.assertEqual(len(records), 100)
            self.assertEqual({(r['site'], r['tile']) for r in records}, expected)
            success = set()
            for r in records:
                if r['outcome'] == 'noLaunch':
                    self.assertEqual(float(r['seconds']), 0)
                    continue
                self.assertEqual(r['outcome'], 'success')
                self.assertGreater(float(r['gapM']), 0)
                self.assertLess(float(r['endWheelRadSec']), .01)
                if name == 'contact':
                    self.assertGreater(float(r['minSupportM']), 0)
                success.add((r['site'], r['tile']))
            self.assertEqual(len(success), 42)
            parked.append(success)
        self.assertEqual(*parked)
        self.assertEqual(len([s for s, _ in parked[0] if s in ('Site20','Site23')]), 22)

    def test_pairing_and_faults(self):
        paired = rows('matlab-paired.csv')
        self.assertEqual(len(paired), 200)
        self.assertEqual(len({(r['version'],r['tile'],r['scenario'],r['detector']) for r in paired}), 200)
        self.assertEqual([sum(r['outcome']=='success' and r['version']==v for r in paired)
                          for v in ('4','5')], [100,96])
        self.assertEqual({r['tile'] for r in paired if r['outcome']=='abort'}, {'9318','9321'})
        faults = rows('matlab-faults.csv')
        self.assertEqual((len(faults),sum(r['outcome']=='abort' for r in faults)), (16,9))
        self.assertTrue(all(float(r['endWheelRadSec']) < .01 for r in faults))

    def test_plant_evidence(self):
        for file in ('selene5PhysicalLoop.slx','selene5LunarBench.slx'):
            with zipfile.ZipFile(ROOT / 'models' / 'v5' / file) as z:
                self.assertIsNone(z.testzip())
        first, revised, fine = (rows(n+'.csv') for n in ('bench-early','simscape','bench-fine'))
        self.assertEqual([len(v) for v in (first,revised,fine)], [50,50,5])
        self.assertEqual([sum(int(a['passed']) for a in v) for v in (first,revised,fine)], [0,50,5])
        for a,b in zip(first,revised):
            for key in ('id','targetRadSec','steeringRad'):
                self.assertEqual(a[key],b[key])
            self.assertLess(abs(float(b['preloadN']) - 27.2*1.62),2.5)
            self.assertLess(float(b['endSpeed']),.025)
            self.assertLessEqual(float(b['peakTorqueNm']),.9501)
        for a,b in zip(fine,revised):
            self.assertLess(abs(float(a['brakingTravelM'])-float(b['brakingTravelM'])),.00001)

    def test_transport_evidence(self):
        for file,passes in (('dds-cold.csv',28),('dds.csv',30)):
            data = rows(file)
            self.assertEqual((len(data),sum(int(r['passed']) for r in data)), (30,passes))
            self.assertEqual(sum(int(r['delivered']) for r in data),1325)
            self.assertTrue(all(r['parked']=='1' and float(r['endSpeed'])==0 for r in data))
        for r in rows('dds.csv'):
            self.assertLess(float(r['roundTripMaxMs']),250)
            if r['scenario']!='nominal':
                self.assertLessEqual(int(r['zeroTick']),27)
        db, = (ARCHIVE / 'command-bag').glob('*.db3')
        con=sqlite3.connect(db.as_uri()+'?mode=ro&immutable=1',uri=True)
        try:
            self.assertEqual(con.execute('pragma integrity_check').fetchone(),('ok',))
            ts=[r[0] for r in con.execute('select timestamp from messages order by timestamp')]
            self.assertEqual(ts,list(range(5050000000,7500000001,50000000)))
        finally:
            con.close()
        for suffix in ('cpp','matlab'):
            data=rows('ros-'+suffix+'.csv')
            self.assertEqual(sum(int(r['ticks']) for r in data),660)
            self.assertTrue(all(float(r['maxError'])==0 and math.isfinite(float(r['medianNsPerTick'])) for r in data))
