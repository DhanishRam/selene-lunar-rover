"""Independent directed-graph oracle and replay checks for the planner experiment."""
import csv
import collections
import json
import unittest

import numpy as np
from tools.compare_plans5 import Grid, ReverseLPA, fresh, EVIDENCE, INF


def reference(grid):
    """Forward Bellman-Ford with explicit full sweeps, distinct from reverse searches."""
    if grid.block[grid.s] or grid.block[grid.t]:
        return INF
    cost = [INF]*grid.n
    cost[grid.s] = 0
    for _ in range(grid.n-1):
        previous = cost.copy()
        for u in range(grid.n):
            if grid.block[u]:
                continue
            for v, weight in grid.cost[u].items():
                if not grid.block[v]:
                    cost[v] = min(cost[v],previous[u]+weight)
        if previous==cost:
            break
    return cost[grid.t]


class TestPlanners(unittest.TestCase):
    def test_cost_changes_and_disconnection(self):
        rng = np.random.default_rng(7104)
        states = set()
        for _ in range(8):
            h,w=5,7
            grid=Grid(dict(z=rng.normal(size=(h,w)), penalty=rng.uniform(size=(h,w)),
                           blocked=rng.uniform(size=(h,w))<.1, start=(0,2),goal=(6,2)))
            grid.block[grid.s]=grid.block[grid.t]=False
            lpa=ReverseLPA(grid)
            # Close a wall and reopen, then issue isolated seeded toggles.
            wall=[i*w+3 for i in range(h)]
            for u in wall:
                grid.block[u]=False
            toggles=[int(i) for i in rng.integers(0,h*w,50) if i not in (grid.s,grid.t)]
            for u in [None]+wall+wall[::-1]+toggles:
                if u is not None:
                    grid.block[u]=not grid.block[u]
                val=reference(grid)
                states.add(val==INF)
                for g,_ in (lpa.repair(u),fresh(grid,True),fresh(grid,False)):
                    self.assertEqual(g[grid.s],val)
                    self.assertEqual(bool(grid.path(g)),val!=INF)
        self.assertEqual(states,{True,False})

    def test_recorded_evidence(self):
        with (EVIDENCE/'planner-trials.csv').open() as f:
            rows=list(csv.DictReader(f))
        report=json.loads((EVIDENCE/'planner-summary.json').read_text())
        groups=collections.defaultdict(list)
        for r in rows:
            self.assertIn(r['site'],('Site01','Site04'))
            groups[(r['site'],r['tile'],r['event'],r['repeat'])].append(r)
        self.assertEqual(len(groups),report['unique_queries']*report['repeats'])
        for selections in groups.values():
            self.assertEqual(len(selections),3)
            self.assertEqual({r['method'] for r in selections},{'lpa','astar','dijkstra'})
            self.assertEqual(len({(r['x'],r['y'],r['cost_nWh'],r['reachable']) for r in selections}),1)
