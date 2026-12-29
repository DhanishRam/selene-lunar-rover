"""Portable navigation tests including off-nominal and no-launch cases."""
import json
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from tools import nav5 as nav
from tools.lunar import survey


def flat():
    return survey(np.zeros((11,13)))


class Navigation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp=tempfile.TemporaryDirectory()
        cls.fn=staticmethod(nav.detector(cls.tmp.name))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_flat_and_closed_corridor(self):
        world=flat()
        world['blocked'][:11]=True
        world['blocked'][14:]=True
        for p in nav.STRATEGIES:
            path,_=nav.astar(world,nav.inflate(world['blocked']),p)
            self.assertEqual(path,[(i,12) for i in range(2,35)])
            trial=nav.run(world,'fixture',1,31,p,self.fn)
            self.assertEqual(trial['outcome'],'arrived')
            self.assertGreater(trial['clearance_m'],0)
        world['blocked'][11:14,17]=True
        trial=nav.run(world,'fixture',1,31,'grade',self.fn)
        self.assertEqual((trial['outcome'],trial['reason'],trial['ticks']),('no-launch','unreachable',0))

    def test_no_endpoint_relocation(self):
        world=flat()
        world['blocked'][11,3]=True
        trial=nav.run(world,'fixture',1,20,'grade',self.fn)
        self.assertEqual((trial['outcome'],trial['reason'],trial['ticks']),('no-launch','endpoint',0))
        self.assertEqual(trial['distance_m'],'')

    def test_sweep_resolves_interior_contacts(self):
        mask=np.zeros((9,9),dtype=bool)
        mask[4,4]=True
        self.assertAlmostEqual(nav.clearance(mask,[(3,4),(5,4)]),-.79)
        self.assertAlmostEqual(nav.clearance(mask,[(3,5),(5,5)]),.21)
        self.assertAlmostEqual(nav.clearance(mask,[(3,4),(3,4)]),.21)

    def test_command_loss_and_replay(self):
        first=[]
        second=[]
        a=nav.run(flat(),'fixture',1,35,'grade',self.fn,trace=first)
        b=nav.run(flat(),'fixture',1,35,'grade',self.fn,fault='command-loss',trace=second)
        self.assertEqual(first[:119],second[:119])
        self.assertEqual(a['outcome'],'arrived')
        self.assertEqual((b['outcome'],b['reason'],b['stopped']),('protective stop','watchdog',1))
        self.assertTrue(all(r['command_v']==r['command_w']==0 for r in second[119:]))

    def test_timeout_reserves_braking(self):
        with patch.object(nav,'N',200):
            trial=nav.run(flat(),'fixture',1,21,'distance',self.fn)
        self.assertEqual((trial['outcome'],trial['stopped']),('deadline',1))

    def test_detector_confusion_direction(self):
        # The relative velocity deficit is one on a rolling but acceleration-free record.
        inputs=[(.6,.6,0,0,0,0)]*10
        negative=nav.slip_metrics(self.fn,inputs,[(0,.6)]*10)
        self.assertEqual((negative['fixed_fp'],negative['fixed_fn']),(2,0))
        positive=nav.slip_metrics(self.fn,[(0,0,0,0,0,0)]*10,[(.4,.6)]*10)
        self.assertEqual((positive['fixed_fp'],positive['fixed_fn']),(0,2))

    def test_no_invalid_detector_ticks(self):
        with self.assertRaises(ValueError):
            nav.slip_metrics(self.fn,[(.2,.2,0,0,4,0)]*10,[(0,.2)]*10)
        with self.assertRaises(ValueError):
            nav.slip_metrics(self.fn,[(.2,.2,np.nan,0,0,0)]*10,[(0,.2)]*10)

    def test_data_and_source_consistency(self):
        evidence=nav.ROOT/'documentation/evidence/v5'
        rows=nav.load_csv(evidence/'nav-trials.csv')
        nav.verify(rows)
        summary=json.loads((evidence/'nav-summary.json').read_text())
        for site in nav.SITES:
            self.assertEqual(nav.contrast([r for r in rows if r['site']==site]),summary[site])
        r=next(r for r in rows if (r['site'],r['tile'],r['policy'])==('Site01',13,'grade'))
        new=nav.run(nav.terrain('Site01',13),'Site01',13,r['seed'],'grade',self.fn)
        for k in r:
            if k in nav.TIMING:
                continue
            if isinstance(r[k],float):
                self.assertAlmostEqual(new[k],r[k],places=7)
            else:
                self.assertEqual(new[k],r[k])


if __name__=='__main__':
    unittest.main()
