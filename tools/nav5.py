"""Paired portable SELENE drive study. See documentation/PROTOCOL5.md and NAV5.md."""
import argparse
import csv
import ctypes
import hashlib
from heapq import heappush, heappop
import json
from math import atan, cos, sin, degrees, hypot, pi, tan, radians, sqrt
from pathlib import Path
import platform
import resource
import subprocess
import sys
import tempfile
from time import perf_counter, process_time

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'ros2_ws/src/selene_ros'))
from selene_ros import core

if __package__:
    from .lunar import terrain
else:
    from lunar import terrain

DT, N, ENERGY, LIMIT = .05, 3300, .75, tan(radians(15))
START, GOAL = (2,12), (34,12)
STRATEGIES = ('distance','grade')
METHODS = ('fixed','tree','guarded')
COUNTS = tuple(method+'_'+field for method in METHODS for field in ('tp','fp','fn','tn'))
RESULTS = ROOT/'results/v5/nav'
KIT = ROOT/'tools/nav5_slip.cpp'


def detector(folder):
    file=Path(folder)/'nav5.so'
    subprocess.run(['c++','-O3','-std=c++17','-shared','-fPIC',str(KIT),'-o',str(file)],check=True)
    fn = ctypes.CDLL(str(file)).evaluate_windows
    fn.argtypes=[np.ctypeslib.ndpointer(dtype=np.float64,ndim=2,flags='C_CONTIGUOUS'),
                 ctypes.c_size_t, np.ctypeslib.ndpointer(dtype=np.uint8,ndim=2,flags='C_CONTIGUOUS')]
    fn.restype=ctypes.c_int
    return fn


def slip_metrics(fn, measurements, truth):
    """Evaluate a common sensor record before exposing independent truth labels."""
    a = np.ascontiguousarray(measurements, dtype=np.float64)
    if a.shape!=(len(truth),6) or not np.isfinite(a).all() or len(a) < 5:
        raise ValueError('Invalid sensor history')
    out = np.zeros((len(a)//5,3),dtype=np.uint8)
    if fn(a,len(a),out)!=len(out):
        raise ValueError('Portable detector rejected sensor history')
    ticks=np.arange(5,len(a)+1,5)
    begin=np.maximum(0,ticks-10)
    cs=np.vstack((np.zeros(2),np.cumsum(truth,axis=0)))
    means=(cs[ticks]-cs[begin])/(ticks-begin)[:,None]
    positive=(means[:,0]>=.20) & (means[:,1]>.15)
    totals={}
    for name,pred in zip(METHODS,out.T):
        code=(~positive).astype(int)+2*(1-pred)  # TP, FP, FN, TN in this order
        for label,n in zip(('tp','fp','fn','tn'),np.bincount(code,minlength=4)):
            totals[name+'_'+label]=int(n)
    return totals


def synthetic(seed):
    """Unscreened artificial test sites. Seeds do not identify lunar features."""
    rng = np.random.default_rng(seed)
    X,Y=np.meshgrid(np.arange(37.),np.arange(25.))
    z=.24*np.sin(.36*X+.11*Y+rng.uniform(0,6))+.18*np.cos(.41*Y+rng.uniform(0,6))
    for _ in range(9):
        r=rng.uniform(1.9,4.4)
        x,y=rng.uniform(6,30),rng.uniform(2,22)
        rho=((X-x)**2+(Y-y)**2)/(2*r*r)
        z+=rng.uniform(-1.3,.8)*np.exp(-rho)
    z+=rng.normal(0,.015,z.shape)
    gy,gx=np.gradient(z)
    slope=np.hypot(gx,gy)
    patch=np.lib.stride_tricks.sliding_window_view(np.pad(z,1,mode='edge'),(3,3))
    delta=np.array([-1,0,1])
    errors=(patch-patch.mean(axis=(-1,-2))[...,None,None]-
            gx[...,None,None]*delta-gy[...,None,None]*delta[:,None])
    rough=np.sqrt((errors**2).mean(axis=(-1,-2)))
    blocked=(slope>=LIMIT)|(rough>=1)|(X==0)|(X==36)|(Y==0)|(Y==24)
    for x in (12,24):
        y=int(rng.integers(9,16))
        blocked[y-1:y+2,x]=True
    blocked[rng.integers(3,22,6),rng.integers(5,32,6)]=True
    return dict(z=z,slope=slope,roughness=rough,blocked=blocked,
                normals=np.stack((-gx,-gy,np.ones_like(z)),axis=-1)/np.sqrt(1+slope[...,None]**2))


def inflate(mask):
    return np.lib.stride_tricks.sliding_window_view(np.pad(mask,1),(3,3)).any(axis=(-1,-2))


def astar(d, mask, policy):
    """Common four-neighbour A* with directed positive uphill work."""
    if mask[START[1],START[0]] or mask[GOAL[1],GOAL[0]]:
        return [],0
    if policy not in STRATEGIES:
        raise ValueError('Unknown policy')
    grade = policy=='grade'
    q=[(0,0.,START)]
    cost={START:0.}
    parent={START:None}
    n=0
    while q:
        _,g,p=heappop(q)
        if g>cost[p]:
            continue
        n+=1
        if p==GOAL:
            path=[]
            while p is not None:
                path.append(p)
                p=parent[p]
            return path[::-1],n
        x,y=p
        for i,j in ((x+1,y),(x-1,y),(x,y-1),(x,y+1)):
            if mask[j,i]:
                continue
            new=g+1
            if grade:
                rise=max(0.,d['z'][j,i]-d['z'][y,x])
                new+=.9*d['slope'][j,i]+.35*d['roughness'][j,i]+27.2*1.62*rise/(.78*18.)
            v=(i,j)
            if new<cost.get(v,float('inf')):
                cost[v]=new
                parent[v]=p
                heappush(q,(new+abs(34-i)+abs(12-j),new,v))
    return [],n


def simplify(path):
    return [b for a,b,c in zip(path,path[1:],path[2:])
            if a[0]!=c[0] and a[1]!=c[1]]+[path[-1]]


def motor(current,target):
    if current*target<0:
        target=0.
    bound=DT*.14*(16 if abs(target)<abs(current) else 9)
    return current+max(-bound,min(target-current,bound))


def clearance(mask,trajectory):
    """A bound on the entire swept disc. Evaluate exact near-contact segments."""
    y,x=np.nonzero(mask)
    xy=np.asarray(trajectory)
    step=np.hypot(*np.diff(xy,axis=0).T)
    r2=(xy[:,0,None]-x)**2+(xy[:,1,None]-y)**2
    distances=np.sqrt(np.min(r2,axis=1))
    bound=np.minimum(distances[1:],distances[:-1])-.5*step-.79
    # Any interior point is <= half the segment length from one endpoint.
    # Resolve a nonpositive lower bound independently before calling contact.
    for i in np.flatnonzero(bound<=0):
        vec=xy[i+1]-xy[i]
        rel=np.column_stack((x,y))-xy[i]
        frac=np.clip((rel@vec)/max(1e-30,vec@vec),0,1)
        bound[i]=np.min(np.linalg.norm(rel-frac[:,None]*vec,axis=1))-.79
    return float(bound.min())


def run(d,site,tile,seed,policy,fn,fault='none',trace=None,*,grade_cap=None):
    # In the original campaign the cost and speed policies were coupled.
    if grade_cap is None:
        grade_cap = policy == 'grade'
    elif not isinstance(grade_cap, bool):
        raise ValueError('grade_cap must be a boolean or None')
    begin,cpu=perf_counter(),process_time()
    plan_time=perf_counter()
    mask=inflate(d['blocked'])
    excluded=mask[12,2] or mask[12,34]
    path,n=([],0) if excluded else astar(d,mask,policy)
    metrics=dict(site=site,tile=tile,seed=seed,policy=policy,fault=fault,
                 outcome='no-launch',reason='endpoint' if excluded else 'unreachable',
                 plan_ms=1000*(perf_counter()-plan_time),expanded=n,planned_m='',ticks=0,
                 seconds='',distance_m='',Wh='',reserve_fraction='',goal_m='',clearance_m='',
                 rmse_m='',max_error_m='',pitch_deg='',roll_deg='',stability_violations=0,
                 collisions=0,stopped='',wall_ms=0,cpu_ms=0,rtf='',**dict.fromkeys(COUNTS,0))
    if not path:
        metrics.update(wall_ms=1000*(perf_counter()-begin),cpu_ms=1000*(process_time()-cpu))
        return metrics
    metrics['planned_m']=len(path)-1
    targets=simplify(path)
    noise=np.random.default_rng(seed+200000).standard_normal((N,7)).tolist()
    normals=d['normals'].tolist()
    slopes=d['slope'].tolist()
    rough=d['roughness'].tolist()
    local=core.Localizer()
    arrival=core.Arrival()
    x,y=map(float,START)
    energy=.19 if fault=='low-charge' else ENERGY
    initial=energy
    yaw=left=right=speed=travel=v=w=pitch=roll=0.
    max_error=sse=0.
    latch=''
    stopped_ticks=violations=0
    trajectory=[START]
    readings,labels=[],[]
    for tick,s in enumerate(noise,1):
        t=tick*DT
        ns=tick*core.TICK
        # Simulator. Commands from the previous observation only.
        left=motor(left,v-.29*w)
        right=motor(right,v+.29*w)
        i,j=round(x),round(y)
        nx,ny,nz=normals[j][i]
        slope,r=slopes[j][i],rough[j][i]
        loss=min(.15,.02+.20*slope+.05*r)
        if (seed%2==0 and 8<=t<11) or (fault=='slip' and 6<=t<12):
            loss+=.38
        old=speed
        speed=.5*(left+right)*(1-loss)
        rate=(right-left)*(1-loss)/.58
        heading=yaw+rate*DT/2
        c,b=cos(heading),sin(heading)
        longitudinal=-(nx*c+ny*b)/nz
        lateral=(nx*b-ny*c)/nz
        pitch=max(pitch,abs(degrees(atan(longitudinal))))
        roll=max(roll,abs(degrees(atan(lateral))))
        violations+=int(abs(longitudinal)*.283>.4 or abs(lateral)*.283>.29)
        step=speed*DT
        x+=step*c
        y+=step*b
        yaw+=DT*rate
        trajectory.append((x,y))
        travel+=abs(step)
        watts=(8+(6+8*r)*abs(speed)+1.1*abs(rate)+
               4*(abs(left)+abs(right))*loss+27.2*1.62*max(0.,longitudinal*speed)/.78)
        energy-=watts*DT/3600
        # Measurements. Only encoder, gyro, acceleration, fix and battery cross the boundary.
        enc_l,enc_r=left+.002*s[0],right+.002*s[1]
        gyro=rate+.0005+.003*s[2]
        accel=(speed-old)/DT+.01*s[3]
        charge=energy/ENERGY+.0002*s[6]
        fix_tick=0
        correction=0.
        if (tick==1 or tick%10==0) and not (fault=='blackout' and t>=5):
            old_x,old_y=local.x,local.y
            if local.fix(ns,x+.025*s[4],y+.025*s[5]):
                fix_tick=tick
                if tick>1:
                    correction=(local.x-old_x)*cos(local.yaw)+(local.y-old_y)*sin(local.yaw)
        pose=local.update(ns,enc_l/.14,enc_r/.14,gyro)
        readings.append((enc_l,enc_r,gyro,accel,fix_tick,correction))
        labels.append((loss,abs((left+right)*.5)))
        # Policy. Ground truth is used below only for scoring.
        if not latch:
            if pose is None:
                latch='stale pose'
            elif charge<.115:
                latch='reserve'
            elif tick>=N-10:
                latch='deadline'
            elif fault=='command-loss' and t>=6:
                latch='watchdog'
        if latch:
            v=w=0.
        else:
            px,py,angle,_=pose
            cap=.66
            if grade_cap:
                si,sj=max(0,min(36,round(px))),max(0,min(24,round(py)))
                cap*=1-.4*min(1.,slopes[sj][si]/LIMIT)
            v,w=core.follow(targets,(px,py,angle),cap)
            if not targets and arrival.update(pose,GOAL):
                latch='goal'
        # Validation, excluded from all actuation.
        error=hypot(local.x-x,local.y-y)
        max_error=max(max_error,error)
        sse+=error*error
        stopped_ticks=stopped_ticks+1 if max(abs(enc_l),abs(enc_r))<.01 else 0
        if trace is not None:
            trace.append(dict(t=t,x=x,y=y,yaw=yaw,estimate_x=local.x,estimate_y=local.y,
                              estimate_yaw=local.yaw,v=speed,w=rate,left_mps=enc_l,right_mps=enc_r,
                              gyro=gyro,accel=accel,command_v=v,command_w=w,Wh=energy,
                              pitch_deg=degrees(atan(longitudinal)),roll_deg=degrees(atan(lateral)),
                              fix_tick=fix_tick,correction=correction,latch=latch))
        if not (0<=x<=36 and 0<=y<=24):
            latch='outside map'
            break
        if latch and stopped_ticks>=5:
            break
    gap=clearance(d['blocked'],trajectory)
    residual=hypot(x-34,y-12)
    still=max(abs(left),abs(right))<.01
    if gap<=0 or violations or not still or energy<.1*ENERGY or latch=='outside map':
        outcome='unsafe'
    elif latch=='deadline':
        outcome='deadline'
    elif latch=='goal' and residual<=1:
        outcome='arrived'
    else:
        outcome='protective stop'
    metrics.update(slip_metrics(fn,readings,labels))
    elapsed=perf_counter()-begin
    metrics.update(outcome=outcome,reason=latch,ticks=tick,seconds=t,distance_m=travel,
                   Wh=initial-energy,reserve_fraction=energy/ENERGY,goal_m=residual,clearance_m=gap,
                   rmse_m=sqrt(sse/tick),max_error_m=max_error,pitch_deg=pitch,roll_deg=roll,
                   stability_violations=violations,collisions=int(gap<=0),stopped=int(still),
                   wall_ms=elapsed*1000,cpu_ms=1000*(process_time()-cpu),rtf=t/elapsed)
    return metrics


SITES=('Site01','Site04','Site20','Site23')
OUTCOMES=('arrived','no-launch','protective stop','deadline','unsafe')
FAULTS=('none','blackout','command-loss','low-charge','slip')
TIMING=('plan_ms','cpu_ms','wall_ms','rtf')


def write_csv(file,rows):
    with file.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)


def assignments():
    for seed in range(8501,9001):
        yield 'synthetic',seed,seed,synthetic(seed)
    for n,site in enumerate(SITES,1):
        for tile in range(1,26):
            yield site,tile,9000+100*n+tile,terrain(site,tile)


def verify(rows):
    """Check the full assignment set independently of the observed outcomes."""
    keys={(r['site'],r['tile'],r['seed'],r['policy']) for r in rows}
    expected={('synthetic',s,s,pol) for s in range(8501,9001) for pol in STRATEGIES}
    expected.update((name,i,9000+k*100+i,pol) for k,name in enumerate(SITES,1)
                    for i in range(1,26) for pol in STRATEGIES)
    assert keys==expected and len(rows)==len(keys)==1200
    assert all(row['fault']=='none' for row in rows)
    for r in rows:
        assert r['outcome'] in OUTCOMES
        assert (r['ticks']==0)==(r['outcome']=='no-launch')
        assert all(sum(r[m+'_'+x] for x in ('tp','fp','fn','tn'))==r['ticks']//5 for m in METHODS)
        assert len({r[m+'_tp']+r[m+'_fn'] for m in METHODS})==1
        if r['outcome']=='no-launch':
            assert r['reason'] in ('endpoint','unreachable') and r['seconds']==''
        if r['outcome']=='arrived':
            assert (r['stopped'] and r['goal_m']<=1 and r['seconds']<=165 and
                    r['reserve_fraction']>=.1 and r['clearance_m']>0 and
                    r['stability_violations']==0 and not r['collisions'])


def study(out):
    out=Path(out)
    out.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory() as folder:
        fn=detector(folder)
        start,cpu=perf_counter(),process_time()
        rows=[]
        sample=[]
        for site,tile,seed,d in assignments():
            # Alternate order to reduce drift in paired wall time.
            for strategy in STRATEGIES[::1 if seed%2 else -1]:
                trace=sample if (site,tile,strategy)==('Site01',13,'grade') else None
                rows.append(run(d,site,tile,seed,strategy,fn,trace=trace))
            if len(rows)%100==0:
                print(f'{len(rows)} / 1200 assignments in {perf_counter()-start:.1f} s',flush=True)
        elapsed=perf_counter()-start
        used=process_time()-cpu
        peak=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        profile=dict(wall_s=elapsed,cpu_s=used,peakRSS_bytes=peak if sys.platform=='darwin' else 1024*peak,
                     cpu_mean_cores=used/elapsed,os=platform.system(),arch=platform.machine(),
                     python=platform.python_version(),numpy=np.__version__)
        verify(rows)
        # Dedicated paired fault panel, separate from geographic evaluation.
        d=terrain('Site01',13)
        faults=[run(d,'Site01',13,seed,policy,fn,fault)
                for seed in range(9701,9706) for policy in STRATEGIES for fault in FAULTS]
        write_csv(out/'nav-synthetic-faults.csv',synthetic_fault_panel(fn))
        write_csv(out/'nav-trials.csv',rows)
        write_csv(out/'nav-faults.csv',faults)
        write_csv(out/'nav-drive.csv',sample)
        (out/'nav-host.json').write_text(json.dumps(profile,indent=2)+'\n')
    return rows,faults


def synthetic_fault_panel(fn):
    """Additional ten unscreened terrains. Never pooled with the primary rows."""
    rows=[]
    for seed in range(9011,9021):
        d=synthetic(seed)
        for policy in STRATEGIES:
            for fault in FAULTS:
                rows.append(run(d,'synthetic',seed,seed,policy,fn,fault))
    return rows


def safe_ratio(a,b):
    return a/b if b else None


def confusion(rows,method):
    counts={k:sum(r[method+'_'+k] for r in rows) for k in ('tp','fp','fn','tn')}
    tp,fp,fn=counts['tp'],counts['fp'],counts['fn']
    return dict(**counts,n=sum(counts.values()),precision=safe_ratio(tp,tp+fp),
                recall=safe_ratio(tp,tp+fn),F1=safe_ratio(2*tp,2*tp+fp+fn))


def describe(rows):
    moved=[r for r in rows if r['ticks']>0]
    tallies={k:sum(r['outcome']==k for r in rows) for k in OUTCOMES}
    result=dict(assigned=len(rows),moved=len(moved),outcomes=tallies,
                refusals={k:sum(r['reason']==k for r in rows) for k in ('endpoint','unreachable')},
                collisions=sum(r['collisions'] for r in rows),
                unstable_ticks=sum(r['stability_violations'] for r in rows),
                slip={m:confusion(rows,m) for m in METHODS})
    if moved:
        result.update(min_clearance_bound_m=min(r['clearance_m'] for r in moved),
                      max_position_error_m=max(r['max_error_m'] for r in moved),
                      peak_pitch_deg=max(r['pitch_deg'] for r in moved),
                      peak_roll_deg=max(r['roll_deg'] for r in moved),
                      median_plan_ms=float(np.median([r['plan_ms'] for r in moved])),
                      median_rtf=float(np.median([r['rtf'] for r in moved])),
                      mean_launch_cpu_ms=float(np.mean([r['cpu_ms'] for r in moved])),
                      mean_launch_wall_ms=float(np.mean([r['wall_ms'] for r in moved])))
    return result


def contrast(rows,bootstrap=False):
    a,b=[sorted([r for r in rows if r['policy']==p],key=lambda r:r['seed']) for p in STRATEGIES]
    assert len(a)==len(b) and all(x['seed']==y['seed'] for x,y in zip(a,b))
    common=[(x,y) for x,y in zip(a,b) if x['outcome']==y['outcome']=='arrived']
    result=dict(distance=describe(a),grade=describe(b),common_arrivals=len(common),paired={})
    if not common:
        return result
    if bootstrap:
        rng=np.random.default_rng(20261228)
        sampled=rng.integers(0,len(common),size=(5000,len(common)))
    for metric in ('seconds','Wh','distance_m','pitch_deg','roll_deg','rmse_m','clearance_m','plan_ms'):
        pair=np.array([[x[metric],y[metric]] for x,y in common])
        delta=pair[:,1]-pair[:,0]
        summary=dict(distance=float(pair[:,0].mean()),grade=float(pair[:,1].mean()),
                     difference=float(delta.mean()))
        if bootstrap:
            summary['paired_bootstrap95']=np.quantile(delta[sampled].mean(axis=1),[.025,.975]).tolist()
        result['paired'][metric]=summary
    return result


def load_csv(path):
    rows=[]
    with path.open(newline='') as f:
        for row in csv.DictReader(f):
            for key,s in row.items():
                if key in ('site','policy','fault','outcome','reason') or s=='':
                    continue
                row[key]=int(s) if key in COUNTS+('tile','seed','expanded','ticks','collisions','stopped',
                                                  'stability_violations','planned_m') else float(s)
            rows.append(row)
    return rows


def analyse(out):
    out=Path(out)
    rows=load_csv(out/'nav-trials.csv')
    verify(rows)
    splits={'synthetic':('synthetic',),'NASA':SITES,'development':SITES[:2],'heldout':SITES[2:]}
    splits.update((site,(site,)) for site in SITES)
    summary={name:contrast([r for r in rows if r['site'] in choices],name=='synthetic')
             for name,choices in splits.items()}
    for name,filename,start,end in [('lunar_faults','nav-faults.csv',9701,9706),
                                    ('synthetic_faults','nav-synthetic-faults.csv',9011,9021)]:
        panel=load_csv(out/filename)
        keys={(r['seed'],r['policy'],r['fault']) for r in panel}
        assert keys=={(s,p,f) for s in range(start,end) for p in STRATEGIES for f in FAULTS}
        assert len(keys)==len(panel)
        summary[name]={case:describe([r for r in panel if r['fault']==case]) for case in FAULTS}
    stable=[{k:v for k,v in row.items() if k not in TIMING} for row in rows]
    token=json.dumps(stable,sort_keys=True,allow_nan=False).encode()
    summary['deterministic_primary_sha256']=hashlib.sha256(token).hexdigest()
    (out/'nav-summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n')
    return summary


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=RESULTS,help='Study output directory')
    parser.add_argument('--analyse-only',action='store_true',help='Read and verify existing rows')
    args=parser.parse_args()
    if not args.analyse_only:
        study(args.out)
    summary=analyse(args.out)
    for group in ('synthetic','NASA','development','heldout'):
        print(group,{p:summary[group][p]['outcomes'] for p in STRATEGIES})
    print('Primary deterministic digest',summary['deterministic_primary_sha256'])
