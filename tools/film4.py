"""Run python3 tools/film4.py on macOS with NumPy, SciPy, Pillow and swiftc.
Optional --preview DIR writes representative frames without encoding.
The movie uses recorded positions and scans. No simulation is run here.
"""
import argparse
import csv
import json
import math
import subprocess
import tempfile
from functools import lru_cache
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import map_coordinates

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / 'documentation'
FPS, DURATION = 24, 68
W, H = 1280, 720
BG, INK, SOFT, EDGE = '#08131e', '#ecf5fa', '#acbfd0', '#304456'
AQUA, AMBER, RED = '#5debd0', '#ffd188', '#ff8872'
raw = (ROOT / 'docs/telemetry.js').read_text().split(' = ', 1)[1]
V4, _, STOP, V3 = json.loads(raw.strip().removesuffix(';'))
assert [r['outcome'] for r in (V3,V4,STOP)] == ['timeout','success','abort']
assert all(r['seed'] == 6111 for r in (V3,V4,STOP))


def trials(version):
    with (DOC / f'evidence/v4/fresh-v{version}.csv').open() as f:
        rows = sorted(csv.DictReader(f), key=lambda r: (r['seed'],r['scenario'],r['detector']))
    assert len(rows) == 600 and len({r['seed'] for r in rows}) == 100
    return rows


A, B = trials(3), trials(4)
assert all(a[k] == b[k] for a,b in zip(A,B) for k in ('seed','detector','scenario'))
GAP = min(float(r['minGap']) for r in B)


@lru_cache(None)
def face(n, style='medium'):
    name, ix = {'medium':('Avenir Next',5),'bold':('Avenir Next',0),
                'demi':('Avenir Next',2),'mono':('Menlo',0)}[style]
    return ImageFont.truetype('/System/Library/Fonts/' + name + '.ttc',n,index=ix)


def text(d,x,y,s,n=20,col=INK,style='medium',align='l'):
    d.text((x,y),s,anchor=align+'m',font=face(n,style),fill=col)


def head(d,t,title,section):
    d.ellipse((47,29,76,58),fill=AQUA)
    d.ellipse((54,25,78,52),fill=BG)
    text(d,89,45,'S E L E N E   /   4.0',20,INK,'bold')
    text(d,311,45,'LUNAR ROVER SIMULATION',16,SOFT,'demi')
    text(d,1232,45,section,17,AQUA,'mono','r')
    text(d,46,102,title,40,INK,'bold')
    d.rectangle((0,716,W,719),fill=EDGE)
    d.rectangle((0,716,W*t/DURATION,719),fill=AQUA)


@lru_cache(None)
def terrain(w):
    # The traversability grid is shared by all three replays.
    h = w*2//3
    yy,xx = np.mgrid[0:h,0:w]
    z = map_coordinates(np.array(V4['z']),[24-yy*24/h,xx*36/w],order=3,mode='nearest')
    gy,gx = np.gradient(z,w/36)
    shade = np.clip(.34+.27*z-.72*gx-.51*gy,0,1)
    contour = np.clip(1-np.abs(z/.12-np.rint(z/.12))/.034,0,1)
    rgb = np.stack([14+35*shade,31+54*shade,47+58*shade],axis=-1)
    im = Image.fromarray(np.uint8(rgb+contour[:,:,None]*25))
    d = ImageDraw.Draw(im,'RGBA')
    for i in range(0,37,4):
        d.line((i*w/36,0,i*w/36,h),fill=(215,230,255,32),width=2)
        d.line((0,i*w/36,w,i*w/36),fill=(215,230,255,32),width=2)
    for j,row in enumerate(V4['blocked']):
        for i,blocked in enumerate(row):
            if blocked and 0<i<36 and 0<j<24:
                x,y,r = i*w/36,(24-j)*w/36,w/155
                d.ellipse((x-r,y-r,x+r,y+r),fill='#0a1927',outline='#8899a9',width=2)
    d.rectangle((0,0,w-1,h-1),outline='#455b6c',width=2)
    return im


def drawmap(screen,run,time,x0,y0,width,color,scan=False):
    w = width*2
    im = terrain(w).copy()
    d = ImageDraw.Draw(im,'RGBA')
    tick = min(len(run['rows']),max(1,round(time/run['dt'])))
    row = run['rows'][tick-1]
    plan = next(p for p in reversed(run['plans']) if p['tick']<=tick)
    events = [e for e in run['events'] if e['tick']<=tick]
    def xy(pt):
        return np.array((pt[0]*w/36,(24-pt[1])*w/36))
    def circ(p,r,**kw):
        x,y = p
        d.ellipse((x-r,y-r,x+r,y+r),**kw)
    here = xy(row[3:5])
    if scan:
        circ(here,5.3*w/36,fill=(99,247,215,17),outline=(99,247,215,130),width=3)
    for a,b in zip(plan['path'],plan['path'][1:]):
        p,q = xy(a),xy(b)
        length = np.linalg.norm(q-p)
        if length<1: continue
        u = (q-p)/length
        for k in range(0,int(length),31):
            d.line([tuple(p+k*u),tuple(p+min(k+18,length)*u)],fill='#e0e9f6',width=5)
    for point in plan['panel']:
        x,y = xy(point)
        r = w/94
        d.rectangle((x-r,y-r,x+r,y+r),fill=RED,outline='#ffc4a8',width=2)
    for key in ('start','goal'):
        x,y = xy(run[key])
        circ((x,y),16,fill=BG,outline=INK,width=4)
        if key=='goal': circ((x,y),7,fill=INK)
        d.text((max(68,x),y+43),key.upper(),anchor='mm',font=face(29,'bold'),fill=INK,
               stroke_width=4,stroke_fill=BG)
    path=[tuple(xy(r[3:5])) for r in run['rows'][:tick:3]]+[tuple(here)]
    d.line(path,fill='#071723',width=13,joint='curve')
    d.line(path,fill=color,width=8,joint='curve')
    angle = -row[5]
    circ(here,23,fill=BG,outline=color,width=4)
    arrow = [(here[0]+r*math.cos(angle+a),here[1]+r*math.sin(angle+a))
             for a,r in [(0,18),(2.4,17),(math.pi,7),(-2.4,17)]]
    d.polygon(arrow,fill=color)
    screen.paste(im.resize((width,width*2//3),Image.Resampling.BILINEAR),(x0,y0))
    return row,plan,events,tick*run['dt']


def compare(screen,d,t):
    head(d,t,'Can the rover reach its goal in 165 seconds?','01  /  MATCHED REPLAY')
    text(d,48,151,'Map 6111    /    Wheel slip, lost landmarks and two hidden barriers',22,SOFT)
    elapsed = min(165,max(0,(t-1)*11))
    for x,run,tag,col in [(48,V3,'V3',AMBER),(656,V4,'V4',AQUA)]:
        row,plan,events,clock=drawmap(screen,run,elapsed,x,221,576,col)
        ended = clock>=len(run['rows'])*run['dt']
        mode = run['outcome'] if ended else events[-1]['mode']
        text(d,x,195,tag,24,col,'bold')
        text(d,x+59,195,mode.upper(),18,col if ended else INK,'demi')
        text(d,x+576,195,f'{clock:6.2f} s',21,INK,'mono','r')
        distance=math.dist(row[3:5],run['goal'])
        num=sum(e['mode']=='replan' for e in events)
        text(d,x,638,f'{distance:.2f} m to goal',21,INK,'demi')
        text(d,x+576,638,f'{num} replan'+('s' if num!=1 else ''),20,SOFT,'medium','r')
    legend = 'Solid lines show actual travel. Dashed lines show the plan. Coral squares mark detected barriers.'
    if t>=16: legend='V4 stops at the goal after 116.45 s. V3 reaches the deadline 10.12 m short.'
    text(d,48,681,legend,21,AQUA if t>=16 else SOFT,'demi')


def detail(screen,d,t,stop):
    if stop:
        elapsed=min(17.25,(t-45)*1.82)
        run=STOP
        head(d,t,'What if the landmarks never return?','03  /  PROTECTIVE STOP')
        phases=[
            (0,'Blackout test',['In this separate run, landmark','fixes disappear after 5 seconds.']),
            (5.65,'Slowing down',['The last fix is overdue. The','rover slows as uncertainty rises.']),
            (8.25,'Waiting for fixes',['The rover brakes and waits for','two consistent fixes before','it can move again.']),
            (17.25,'Mission aborted',['Nine seconds pass without','a fix. The rover stays stopped.','This counts as a failed arrival.'])]
    else:
        elapsed=float(np.interp(t,[20,24,30,35,38,40,43,45],[0,7.45,22.15,63.7,76.3,83,116.45,116.45]))
        run=V4
        head(d,t,'How V4 repairs the route','02  /  SENSOR REPLAY')
        phases=[
            (0,'Limited visibility',['The circle shows the 5.3 m','sensor range. The rover sees','only nearby barrier cells.']),
            (7.05,'First contact',['One cell blocks the plan.','V4 brakes and updates the','route around the obstruction.']),
            (16.15,'A growing barrier',['Each scan adds cells to the','map. V4 repairs the route when','a new cell threatens its path.']),
            (22.15,'Reusing the search',['V4 updates affected route costs','and reuses the rest. It includes','the time and energy of turns.']),
            (63.7,'Still clear',['The sixth cell leaves the plan','clear. V4 keeps moving.']),
            (76.25,'Second detour',['A new barrier blocks the route.','V4 steers north to pass it.']),
            (116.45,'Goal reached',['The rover stops 0.16 m from','the goal with half its charge.'])]
    col=AMBER if stop else AQUA
    row,plan,events,clock=drawmap(screen,run,elapsed,48,149,756,col,not stop)
    _,title,lines=next(p for p in reversed(phases) if p[0]<=clock)
    x=845
    text(d,x,173,'V4    /    MAP 6111',17,col,'bold')
    text(d,x,231,title,34,INK,'bold')
    for i,line in enumerate(lines): text(d,x,287+31*i,line,22,SOFT)
    d.line((x,399,1231,399),fill=EDGE,width=2)
    repairs=sum(e['mode']=='replan' for e in events)
    metrics=[('Mission time',f'{clock:.2f} s'),('Mode',events[-1]['mode'].upper())]
    metrics += [('Encoder speed',f'{abs(row[8]):.2f} m/s'),('Wait',f'{max(0,clock-8.25):.2f} s')] if stop else [
        ('Mapped cells',str(len(plan['panel']))),('Route repairs',str(repairs))]
    metrics += [('Charge',f'{100*row[6]/run["capacity"]:.1f}%')]
    for i,(name,val) in enumerate(metrics):
        y=438+i*48
        text(d,x,y,name,19,SOFT)
        text(d,1230,y,val,21,col if i==1 else INK,'mono','r')
    text(d,48,686,'Actual track     /     Dashed plan     /     '+('Permanent landmark loss' if stop else 'Coral cells from partial scans'),18,SOFT)


def results(d,t):
    head(d,t,'20 more arrivals on 100 synthetic maps','04  /  PAIRED EVALUATION')
    text(d,48,158,'Each map has three scenarios and two slip detectors. Each dot represents one mission.',22,SOFT)
    for x,rows,tag,col in [(48,A,'V3',AMBER),(656,B,'V4',AQUA)]:
        total=sum(r['outcome']=='success' for r in rows)
        text(d,x,239,tag,28,col,'bold')
        text(d,x+75,237,f'{total} / 600',54,INK,'bold')
        text(d,x+365,244,'arrivals',24,SOFT)
        for j,r in enumerate(rows):
            cx=x+5+(j//6%50)*11.5
            cy=304+(j%6)*13+(j//300)*92
            success=r['outcome']=='success'
            color=(col if success else RED) if (t-57)*340>j else EDGE
            if success:d.ellipse((cx-3.6,cy-3.6,cx+3.6,cy+3.6),fill=color)
            else:d.rectangle((cx-5,cy-5,cx+5,cy+5),fill=color)
        text(d,x,502,'20 missed arrivals shown in coral' if tag=='V3' else 'All 600 missions reached the goal',21,col,'demi')
    d.line((48,551,1232,551),fill=EDGE,width=2)
    text(d,48,606,f'{GAP:.3f} m',42,AQUA,'bold')
    text(d,289,606,'Minimum measured V4 obstacle clearance across all 600 missions',22,INK,'demi')
    text(d,48,677,'Synthetic simulation   /   MATLAB telemetry   /   SELENE 4.0',18,SOFT)


def frame(t):
    screen=Image.new('RGB',(W,H),BG)
    d=ImageDraw.Draw(screen)
    if t<20:compare(screen,d,t)
    elif t<57:detail(screen,d,t,t>=45)
    else:results(d,t)
    return screen


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview',type=Path)
    parser.add_argument('--encoder',type=Path,help='Reuse an existing compiled film4.swift')
    args=parser.parse_args()
    if args.preview:
        args.preview.mkdir(exist_ok=True,parents=True)
        for second in [4,17,25,32,38,44,52,56,63]:
            frame(second).save(args.preview/f'preview-{second}.png')
    else:
        with tempfile.TemporaryDirectory() as folder:
            temp=Path(folder)
            encoder=args.encoder or temp/'encode'
            if not args.encoder:
                subprocess.run(['swiftc','-O',str(ROOT/'tools/film4.swift'),'-o',str(encoder)],check=True)
            target=temp/'selene4.mp4'
            with subprocess.Popen([encoder,target,str(FPS*DURATION)],stdin=subprocess.PIPE) as process:
                for i in range(FPS*DURATION):
                    process.stdin.write(frame(i/FPS).convert('RGBA').tobytes('raw','BGRA'))
                process.stdin.close()
                if process.wait():raise RuntimeError('Encoding failed')
            subprocess.run([encoder,target,'inspect'],check=True)
            target.replace(DOC/'selene4.mp4')
