"""Recompute source-support statistics and paired planner contrasts from raw records."""
import csv
import json
from statistics import median

import numpy as np
if __package__:
    from .compare_plans5 import EVIDENCE
    from .lunar import SITES, support
else:
    from compare_plans5 import EVIDENCE
    from lunar import SITES, support


def support_stats():
    result={}
    for site in SITES:
        records=[support(site,t) for t in range(1,26)]
        count=np.stack([r['count'] for r in records])
        rms=np.stack([r['rms'] for r in records])
        result[site]=dict(occupied=int(np.count_nonzero(count)),pixels=count.size,spots=int(count.sum()),
                          median_rms_m=float(np.median(rms)),max_rms_m=float(np.max(rms)))
    return result


def contrasts():
    with (EVIDENCE/'planner-trials.csv').open() as f:
        rows=list(csv.DictReader(f))
    rng=np.random.default_rng(7166)
    report={}
    for event in ('closure','reopen'):
        data=[r for r in rows if r['event']==event]
        groups=sorted({(r['site'],r['tile']) for r in data})
        delta=[]
        for site,tile in groups:
            trial=[r for r in data if (r['site'],r['tile'])==(site,tile)]
            def center(name,metric):
                return median(int(r[metric]) for r in trial if r['method']==name)
            delta.append([center('lpa',col)-center('astar',col)
                          for col in ('expanded','wall_ns','process_cpu_ns')])
        delta=np.asarray(delta)/[1,1000,1000]
        ids=np.array([s for s,t in groups])
        # Sites are fixed. Resample whole tiles within site, preserving pairing.
        draws=np.hstack([rng.choice(np.flatnonzero(ids==s), size=(10000,int((ids==s).sum())))
                         for s in np.unique(ids)])
        means=delta[draws,:].mean(axis=1)
        info=dict(by_site={str(s):int((ids==s).sum()) for s in np.unique(ids)})
        for j,col in enumerate(('expanded','wall_us','process_cpu_us')):
            info[col]=dict(mean_delta=float(delta[:,j].mean()),
                           p025_p975=np.percentile(means[:,j],[2.5,97.5]).tolist())
        report[event]=info
    return report


if __name__=='__main__':
    out=json.dumps(dict(support=support_stats(),lpa_minus_astar=contrasts()),indent=2)+'\n'
    (EVIDENCE/'planner-analysis.json').write_text(out)
    print(out)
