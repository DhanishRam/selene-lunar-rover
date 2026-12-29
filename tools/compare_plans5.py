"""SELENE 5 planner-only experiment. Development sites only. No missions."""
import argparse
import csv
import json
import math
import platform
from heapq import heappop, heappush
from pathlib import Path
from statistics import median
from time import perf_counter_ns, process_time_ns

import numpy as np

if __package__:
    from .lunar import terrain
else:
    from lunar import terrain

EVIDENCE = Path(__file__).resolve().parents[1] / 'documentation/evidence/v5'
INF = math.inf
BASE = (8/(.86*.965) + 6 + 2*4*.035/.965)  # v4 translation cost, joules per metre
NWH = 1e9/3600


class Grid:
    """Fixed directed costs. The only update is a changed cell occupancy."""
    def __init__(self, survey):
        h, self.w = survey['z'].shape
        self.s, self.t = [int(x+self.w*y) for x,y in (survey['start'],survey['goal'])]
        self.block = survey['blocked'].ravel().tolist()
        self.n = len(self.block)
        self.nb = [[] for _ in range(self.n)]
        self.cost = [{} for _ in range(self.n)]
        self.lb = []
        z, p = survey['z'].ravel().tolist(), survey['penalty'].ravel().tolist()
        for u in range(self.n):
            y, x = divmod(u, self.w)
            distance = abs(x-self.s%self.w) + abs(y-self.s//self.w)
            self.lb.append(math.floor(NWH*BASE)*distance)
            for a,b in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                if 0 <= a < self.w and 0 <= b < h:
                    v = b*self.w+a
                    self.nb[u].append(v)
                    self.cost[u][v] = round(NWH*(BASE + 8*p[v] + 9*max(0,z[v]-z[u])))

    def path(self, g):
        """Same extraction and independent edge re-sum for all three methods."""
        if g[self.s] == INF:
            return []
        u, out, total = self.s, [self.s], 0
        while u != self.t:
            v = min((v for v in self.nb[u] if not self.block[v]),
                    key=lambda v: (self.cost[u][v]+g[v], v))
            assert not self.block[u] and g[u] == self.cost[u][v]+g[v] and g[v] < g[u]
            total += self.cost[u][v]
            u = v
            out.append(u)
        assert total == g[self.s] and not self.block[u]
        return out


def fresh(grid, heuristic):
    """Reverse Dijkstra or A* using original forward edge costs."""
    g = [INF]*grid.n
    if grid.block[grid.s] or grid.block[grid.t]:
        return g, 0
    g[grid.t] = 0
    q = [(grid.lb[grid.t] if heuristic else 0, 0, grid.t)]
    expanded = 0
    while q:
        _, value, u = heappop(q)
        if value != g[u]:
            continue
        expanded += 1
        if u == grid.s:
            break
        for v in grid.nb[u]:
            if grid.block[v]:
                continue
            trial = value + grid.cost[v][u]
            if trial < g[v]:
                g[v] = trial
                heappush(q,(trial+(grid.lb[v] if heuristic else 0),trial,v))
    return g, expanded


class ReverseLPA:
    """Lifelong Planning A* on the reversed graph with a fixed query cell."""
    def __init__(self, grid):
        self.d = grid
        self.g = [INF]*grid.n
        self.rhs = [INF]*grid.n
        self.q = []
        self.update(grid.t)

    def key(self, v):
        cost = min(self.g[v],self.rhs[v])
        return (cost+self.d.lb[v],cost)

    def update(self, u):
        d = self.d
        if d.block[u]:
            self.rhs[u] = INF
        elif u == d.t:
            self.rhs[u] = 0
        else:
            self.rhs[u] = min((d.cost[u][v]+self.g[v] for v in d.nb[u]
                               if not d.block[v]), default=INF)
        if self.g[u] != self.rhs[u]:
            heappush(self.q, (self.key(u),u))

    def repair(self, change=None):
        d,g,rhs,s = self.d,self.g,self.rhs,self.d.s
        if change is not None:
            if change in (d.s,d.t):
                raise ValueError('Experiment endpoints have fixed occupancy')
            # Blocking a vertex changes all incident edges in both directions.
            self.update(change)
            for v in d.nb[change]:
                self.update(v)
        expanded = 0
        if d.block[s] or d.block[d.t]:
            return g, 0
        while self.q:
            key,u = self.q[0]
            if key >= self.key(s) and g[s] == rhs[s]:
                break
            heappop(self.q)
            if g[u] == rhs[u] or key != self.key(u):
                continue
            expanded += 1
            if g[u] > rhs[u]:
                g[u] = rhs[u]
            else:
                g[u] = INF
                self.update(u)
            for v in d.nb[u]:
                self.update(v)
        return g, expanded


def benchmark(site, tile, repeats):
    d = Grid(terrain(site,tile))
    # Pick one interior cell on the reference path outside timed code. Keep
    # infeasible initial cases. They have no route to disrupt or restore.
    ref = d.path(fresh(d,False)[0])
    edits = [('initial',None,False)]
    if ref:
        mid = ref[len(ref)//2]
        edits += [('closure',mid,True),('reopen',mid,False)]
    rows = []
    for rep in range(repeats):
        inc = None
        for event,u,closed in edits:
            if u is not None:
                d.block[u] = closed
            costs = []
            methods = ['dijkstra','astar','lpa']
            index = (tile+rep)%3
            for method in methods[index:]+methods[:index]:
                wall = perf_counter_ns()
                cpu = process_time_ns()
                if method=='lpa':
                    if inc is None:
                        inc = ReverseLPA(d)
                    g, expanded = inc.repair(u)
                else:
                    g, expanded = fresh(d,method=='astar')
                path = d.path(g)
                cpu = process_time_ns()-cpu
                wall = perf_counter_ns()-wall
                costs.append(g[d.s])
                rows.append(dict(site=site,tile=tile,repeat=rep+1,event=event,
                                 x='' if u is None else u%d.w,y='' if u is None else u//d.w,
                                 method=method,reachable=int(bool(path)),
                                 cost_nWh='' if not path else g[d.s],expanded=expanded,
                                 wall_ns=wall,process_cpu_ns=cpu))
            if len(set(costs)) != 1:
                raise RuntimeError((site,tile,event,costs))
    return rows


def run(dst,repeats):
    rows = [r for site in ('Site01','Site04') for tile in range(1,26)
            for r in benchmark(site,tile,repeats)]
    dst.mkdir(parents=True, exist_ok=True)
    with (dst/'planner-trials.csv').open('w',newline='') as f:
        out=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        out.writeheader()
        out.writerows(rows)
    summary = dict(python=platform.python_version(),machine=platform.machine(),
                   repeats=repeats,unique_queries=len(rows)//(3*repeats),mismatches=0)
    for event in ('initial','closure','reopen'):
        part = [r for r in rows if r['event']==event]
        info = dict(queries=len(part)//(3*repeats),
                    reachable=sum(r['reachable'] for r in part)//(3*repeats))
        for name in ('dijkstra','astar','lpa'):
            cases=[r for r in part if r['method']==name]
            info[name]=dict(expanded_total=sum(r['expanded'] for r in cases)//repeats,
                            median_expanded=median(r['expanded'] for r in cases),
                            median_wall_us=median(r['wall_ns'] for r in cases)/1000,
                            median_cpu_us=median(r['process_cpu_ns'] for r in cases)/1000)
        summary[event]=info
    result=json.dumps(summary,indent=2)+'\n'
    (dst/'planner-summary.json').write_text(result)
    print(result)


if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--out',type=Path,default=EVIDENCE)
    ap.add_argument('--repeats',type=int,default=5)
    opts=ap.parse_args()
    if opts.repeats<1: ap.error('repeats must be positive')
    run(opts.out,opts.repeats)
