"""Paired route-cost by speed-limit study with a check-only analysis mode."""
import argparse
from collections import Counter
import csv
from hashlib import sha256
import json
from pathlib import Path
import tempfile

import numpy as np

if __package__:
    from . import nav5
else:
    import nav5

SEEDS = range(15001, 15201)
CELLS = {'A': ('distance', False), 'B': ('distance', True),
         'C': ('grade', False), 'D': ('grade', True)}
ENDPOINTS = ('Wh', 'seconds', 'tilt_deg', 'clearance_m')
FIELDS = ('outcome', 'reason', 'planned_m', 'ticks', 'Wh', 'seconds', 'pitch_deg',
          'roll_deg', 'clearance_m', 'goal_m', 'reserve_fraction', 'collisions',
          'stability_violations', 'stopped')
EVIDENCE = nav5.ROOT / 'documentation/evidence/v5'
OUT = nav5.ROOT / 'results/v5/factorial'
# Columns A, B, C, D. Row names follow the signed contrasts in the protocol.
CONTRASTS = {
    'route': (-.5, -.5, .5, .5), 'cap': (-.5, .5, -.5, .5),
    'interaction': (1, -1, -1, 1), 'C-A': (-1, 0, 1, 0), 'D-B': (0, -1, 0, 1),
    'B-A': (-1, 1, 0, 0), 'D-C': (0, 0, -1, 1), 'D-A': (-1, 0, 0, 1)
}


def routes(terrain):
    mask = nav5.inflate(terrain['blocked'])
    paths = {p: nav5.astar(terrain, mask, p)[0] for p in nav5.STRATEGIES}
    return {p: (sha256(bytes(x for point in path for x in point)).hexdigest() if path else '')
            for p, path in paths.items()}


def run(folder):
    folder.mkdir(parents=True, exist_ok=True)
    rows = []
    with tempfile.TemporaryDirectory() as build:
        fn = nav5.detector(build)
        for seed in SEEDS:
            terrain = nav5.synthetic(seed)
            signatures = routes(terrain)
            for cell in (CELLS if seed % 2 else reversed(CELLS)):
                cost, cap = CELLS[cell]
                r = nav5.run(terrain, 'synthetic', seed, seed, cost, fn, grade_cap=cap)
                rows.append(dict(seed=seed, cell=cell, cost=cost, cap=int(cap),
                                 path_sha256=signatures[cost], **{k: r[k] for k in FIELDS}))
            if len(rows) % 200 == 0:
                print(f'{len(rows)} assignments simulated', flush=True)
    nav5.write_csv(folder / 'factorial.csv', rows)


def contrasts(values):
    """Resample whole map blocks so each draw preserves all four conditions."""
    v = np.asarray(values, dtype=float)
    if v.ndim != 2 or v.shape[1] != 4 or len(v) == 0 or not np.isfinite(v).all():
        raise ValueError('Expected complete, finite, paired outcomes')
    d = v @ np.asarray(list(CONTRASTS.values())).T
    draw = np.random.default_rng(55205).integers(len(v), size=(5000, len(v)))
    means = np.vstack([d[part].mean(axis=1) for part in np.array_split(draw, 20)])
    summary = np.vstack((d.mean(axis=0), np.percentile(means, [2.5, 97.5], axis=0))).T
    return {k: np.round(effect, 8).tolist() for k, effect in zip(CONTRASTS, summary)}


def check_row(row):
    cost, cap = CELLS[row['cell']]
    if (row['cost'], int(row['cap'])) != (cost, int(cap)) or row['outcome'] not in nav5.OUTCOMES:
        raise ValueError('Treatment or outcome mismatch')
    if row['outcome'] == 'no-launch':
        if int(row['ticks']) or row['path_sha256'] or any(row[k] for k in ['Wh', 'seconds', 'planned_m']):
            raise ValueError('Spurious launch')
        return
    if not row['path_sha256'] or int(row['ticks']) <= 0 or float(row['seconds']) != int(row['ticks'])*nav5.DT:
        raise ValueError('Missing route or inconsistent elapsed time')
    if row['outcome'] == 'arrived' and not (
            row['reason'] == 'goal' and int(row['stopped']) == 1 and float(row['goal_m']) <= 1
            and float(row['clearance_m']) > 0 and float(row['reserve_fraction']) >= .1
            and not int(row['collisions']) and not int(row['stability_violations'])):
        raise ValueError('Arrival criteria failed')


def analyse(rows):
    records = {(int(r['seed']), r['cell']): r for r in rows}
    if len(records) != len(rows) or set(records) != {(s, c) for s in SEEDS for c in CELLS}:
        raise ValueError('Assignment grid missing or duplicated')
    for r in rows:
        check_row(r)
    blocks = [[records[s, c] for c in CELLS] for s in SEEDS]
    feasible = changed = 0
    for a, b, c, d in blocks:
        if (a['path_sha256'] != b['path_sha256'] or c['path_sha256'] != d['path_sha256']
                or bool(a['path_sha256']) != bool(c['path_sha256'])):
            raise ValueError('Route mismatch within map')
        feasible += bool(a['path_sha256'])
        changed += a['path_sha256'] != c['path_sha256']
    arrivals = [[int(r['outcome'] == 'arrived') for r in block] for block in blocks]
    common = [b for b, success in zip(blocks, arrivals) if all(success)]
    counts = {c: dict(Counter(records[s, c]['outcome'] for s in SEEDS)) for c in CELLS}
    result = dict(maps=len(blocks), routable=feasible, different_paths=changed,
                  common_arrivals=len(common), outcomes=counts,
                  arrival_percentage_points=contrasts(np.array(arrivals)*100))
    for key in ENDPOINTS:
        values = [[max(float(r['pitch_deg']), float(r['roll_deg'])) if key == 'tilt_deg'
                   else float(r[key]) for r in block] for block in common]
        result[key] = dict(means=dict(zip(CELLS, np.round(np.mean(values, axis=0), 8).tolist())),
                           effects=contrasts(values))
    return result


def score(folder):
    with (folder / 'factorial.csv').open(newline='') as f:
        return analyse(list(csv.DictReader(f)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='rescore the committed CSV only')
    parser.add_argument('--out', type=Path, default=OUT)
    args = parser.parse_args()
    if args.check:
        result = score(EVIDENCE)
        if result != json.loads((EVIDENCE / 'factorial.json').read_text()):
            raise SystemExit('Score mismatch')
    else:
        run(args.out)
        result = score(args.out)
        (args.out / 'factorial.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
