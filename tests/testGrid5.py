"""Recompute terminal and transport decisions from complete Simscape traces."""
import csv
import math
import statistics as st
import unittest
from pathlib import Path

import numpy as np
from tools.lunar import terrain

DATA = Path(__file__).resolve().parents[1] / 'documentation' / 'evidence' / 'v5'


def read(name):
    with (DATA / name).open(newline='', encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def trace(name):
    data = read(name)
    return {k: np.array([float(row[k]) for row in data]) for k in data[0] if k != 'mode'}


class Integration(unittest.TestCase):
    def validate_trace(self, filename):
        t = trace(filename)
        np.testing.assert_array_equal(t['tick'], np.arange(1, 182))
        np.testing.assert_allclose(t['time'], np.arange(181) / 20, atol=1e-9)
        self.assertTrue(all(np.isfinite(column).all() for column in t.values()))
        self.assertTrue(np.all(np.diff(t['Wh']) > 0))
        self.assertTrue(np.all(np.diff(t['watchdog']) >= 0))
        self.assertTrue(np.all(t['latencyMs'] >= 0))
        omega = np.stack([t['omega_'+str(i)] for i in range(1,7)])
        torque = np.stack([t['tau_'+str(i)] for i in range(1,7)])
        self.assertLessEqual(np.max(np.abs(torque)), .95001)
        energy = np.cumsum((8 + np.maximum(0,torque*omega).sum(axis=0) / .78) / 72000)
        np.testing.assert_allclose(t['Wh'], energy-energy[0], atol=1e-10)
        for key in ('vCmd','yawCmd'):
            self.assertTrue(np.all(t[key][t['watchdog']==1] == 0))
        return t

    def test_pilot(self):
        pilot = self.validate_trace('network.csv')
        self.assertFalse(pilot['watchdog'].any())
        self.assertAlmostEqual(math.hypot(pilot['x'][-1]-3,pilot['y'][-1]-12), .0871, places=4)
        self.assertGreater(pilot['speed'][-1],.01)
        self.assertLess(pilot['speed'][-9:].max(),.025)
        repeat = self.validate_trace('network-repeat.csv')
        for k in pilot:
            if k != 'latencyMs':
                np.testing.assert_array_equal(pilot[k],repeat[k])
        self.assertGreater(repeat['latencyMs'][49],250)
        self.assertEqual(repeat['watchdog'][49],0)
        early = self.validate_trace('network-early.csv')
        self.assertEqual(early['watchdog'][0],1)
        self.assertGreater(early['latencyMs'][0],250)
        self.assertTrue(np.all(early['vCmd']==0))

    def test_fixed_assignment_panel(self):
        # Recompute the launch height ranking from the archived elevations.
        eligible = []
        for row in read('matlab-lunar.csv'):
            if row['site'] not in ('Site01','Site04') or row['outcome']!='success':
                continue
            key = (row['site'],int(row['tile']))
            z = terrain(*key)['z']
            corners = [(.45*.70*z[12,2] + .55*.70*z[12,2+i] +
                        .45*.30*z[12+j,2] + .55*.30*z[12+j,2+i] - z[12,2])
                       for i in (-1,1) for j in (-1,1)]
            eligible.append((max(corners),key))
        selected=[key for _,key in sorted(eligible)[:5]]
        self.assertEqual(sorted(selected),[('Site01',7),('Site01',13),('Site01',18),
                                            ('Site01',20),('Site04',23)])
        panel = read('grid.csv')
        self.assertEqual([int(r['id']) for r in panel],list(range(1,51)))
        self.assertEqual({(r['site'],int(r['tile']),int(r['seed']),int(r['loss'])) for r in panel},
                         {(s,k,seed,loss) for s,k in selected for seed in range(501,506) for loss in (0,1)})

    def test_interrupted_assignment_is_preserved(self):
        interrupted, = read('grid-interruptions.csv')
        self.assertEqual((interrupted['id'], interrupted['tick'], interrupted['completeBefore']),
                         ('34','30','33'))
        retry = read('grid.csv')[33]
        for key in ('id', 'site', 'tile', 'seed', 'loss'):
            self.assertEqual(interrupted[key], retry[key])

    def test_rescore_each_run(self):
        for row in read('grid.csv'):
            with self.subTest(case=row['id']):
                t = self.validate_trace('segments/run-%02d.csv' % int(row['id']))
                loss = bool(int(row['loss']))
                speed = t['speed']
                x,y=t['x'][-1],t['y'][-1]
                error=math.hypot(x-3,y-12)
                guard=next((i for i,w in enumerate(t['watchdog'],1) if w),0)
                guard_ok=guard==(52 if loss else 0)
                pos_ok=x<2.8 if loss else error<.35
                motion_ok=speed.max()>.06 and speed[-9:].max()<.025
                latency=t['latencyMs'][:47 if loss else 181]
                # Countercheck every returned command after the timing change.
                # The previous guard and logger used different timer samples.
                if int(row['id']) >= 34:
                    deadline = next((i for i,v in enumerate(latency,1) if v>250),0)
                    self.assertEqual(guard,deadline or (52 if loss else 0))
                if loss and guard_ok:
                    self.assertGreater(t['vCmd'][46],0)
                    for k in ('vCmd','yawCmd'):
                        np.testing.assert_array_equal(t[k][47:51],np.repeat(t[k][46],4))
                metrics=dict(samples=len(speed),endX=x,endY=y,errorM=error,
                             peakSpeed=speed.max(),endSpeed=speed[-1],tailSpeed=speed[-9:].max(),
                             Wh=t['Wh'][-1],guardTick=guard,guardOK=guard_ok,positionOK=pos_ok,
                             motionOK=motion_ok,passed=guard_ok and pos_ok and motion_ok,
                             peakRoll=np.degrees(abs(t['roll'])).max(),
                             peakPitch=np.degrees(abs(t['pitch'])).max(),
                             rmseM=np.sqrt(np.mean((t['x']-t['estX'])**2+(t['y']-t['estY'])**2)),
                             medianMs=st.median(latency),maxMs=latency.max(),rtf=9/float(row['seconds']))
                for name,val in metrics.items():
                    self.assertAlmostEqual(float(row[name]),float(val),places=8,msg=name)
