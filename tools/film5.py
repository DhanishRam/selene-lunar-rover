"""Render the two silent films from recorded SELENE 5 telemetry.

Run python3 tools/film5.py --preview first. Requires Pillow 13 with AVIF,
NumPy and the macOS system fonts, or matching DejaVu fonts on Linux.
"""
from functools import lru_cache
from pathlib import Path
from math import cos,sin,pi,degrees,hypot
import argparse
import csv
import json
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from lunar import terrain, support
from physics5 import Rover
from physics5_validate import CASES
from film5_mp4 import save

ROOT=Path(__file__).resolve().parents[1]
DOC=ROOT/'documentation'
E=DOC/'evidence/v5'
PRE=ROOT/'results/v5/film'
BG='#07141c';DARK='#10242f';INK='#eff7f5';MUTED='#adc3cc';LINE='#305160'
MINT='#63efd0';GOLD='#ffbc6e';RED='#ff9176';BLUE='#7cbdfb'
FPS=20

def read(name):
    with (E/name).open() as f:return list(csv.DictReader(f))

def trace(name):
    data=read(name)
    return {k:np.array([float(r[k] or 'nan') for r in data]) for k in data[0] if k!='guard'}

DRIVE=trace('ros-drive.csv')
RIG=trace('physics-drive.csv')
PLAN=np.array([(float(r['x']),float(r['y'])) for r in read('ros-route.csv')])
MAP=terrain('Site01',13)
COUNT=support()['count']
TRIALS=read('physics-runs.csv')
SOIL=read('physics-soil.csv')
FAULTS=read('ros-offline.csv')
PLANNER=json.loads((E/'planner-summary.json').read_text())
assert len(DRIVE['t'])==821 and len(RIG['t'])==321 and len(TRIALS)==60 and len(FAULTS)==30
assert np.allclose(PLAN[[0,-1]],[[2,12],[10,15]]) and DRIVE['parked'][-1]==1

@lru_cache(None)
def font(n,s):
    name,ix={'b':('Avenir Next',0),'d':('Avenir Next',2),'n':('Avenir Next',5),'m':('Menlo',0)}[s]
    try:return ImageFont.truetype('/System/Library/Fonts/'+name+'.ttc',n,index=ix)
    except OSError:return ImageFont.truetype('DejaVuSans'+('Mono' if s=='m' else '-Bold' if s in 'bd' else '')+'.ttf',n)

def txt(d,x,y,s,n=20,c=INK,style='n',anchor='l'):
    d.text((x,y),s,font=font(n,style),fill=c,anchor=anchor+'m')

def title(d,heading,sub):
    txt(d,48,104,heading,41,INK,'b')
    txt(d,49,154,sub,21,MUTED)

def rule(d,x,y,w):d.line((x,y,x+w,y),fill=LINE,width=1)

def metric(d,x,y,label,value,col=INK,w=407):
    txt(d,x,y,label,19,MUTED)
    txt(d,x+w,y,value,21,col,'m','r')

def note(d,x,y,lines,n=21,c=MUTED):
    for i,line in enumerate(lines):txt(d,x,y+i*(n+8),line,n,c)

def sample(data,t):
    idx=min(len(data['t'])-1,max(0,int(round((t-data['t'][0])/.05))))
    return {k:v[idx] for k,v in data.items()},idx

def circle(d,xy,r,col,outline=None,width=1):
    x,y=xy;d.ellipse((x-r,y-r,x+r,y+r),fill=col,outline=outline,width=width)

def rover(row,angle,scale=377):
    """Orthographic geometry from axle height, steering and shaft traces."""
    factor=2;size=(744*factor,442*factor)
    img=Image.new('RGB',size,BG);d=ImageDraw.Draw(img)
    elev=.39
    ca,sa=cos(angle),sin(angle)
    basis=np.array([[ca,sa,0],[sa*sin(elev),-ca*sin(elev),-cos(elev)]])
    def project(v):
        a=(np.asarray(v)-[0,0,.255])@basis.T*(scale*factor)+np.array(size)*.5
        return a
    def poly(vertices,col,outline=None):
        d.polygon([tuple(x) for x in project(vertices)],fill=col,outline=outline,width=2)
    def seg(vertices,col,width=1):
        d.line([tuple(x) for x in project(vertices)],fill=col,width=max(1,int(width*factor)),joint='curve')
    def dot(x,r,col,border=None):
        circle(d,project(x),r*factor,col,border,3)
    # Re-evaluate the *same* analytic obstacle surface used for physics.
    u=np.arange(-1.6,1.61,.04);v=np.arange(-1.25,1.26,.08)
    U,V=np.meshgrid(u,v)
    x=row['x']+U*cos(row['yaw'])-V*sin(row['yaw'])
    y=row['y']+U*sin(row['yaw'])+V*cos(row['yaw'])
    Z=(.075*np.exp(-((x-1.52)/.29)**2-((y-.29)/.33)**2)
       +.095*np.exp(-((x-2.9)/.45)**2-((y+.29)/.37)**2)+.048*np.exp(-((x-4.27)/.35)**2))
    ground=np.stack([U,V,Z],axis=-1)
    for line in ground[::-1]:
        pts=[tuple(x) for x in project(line)]
        d.polygon(pts+[(pts[-1][0],size[1]+20),(pts[0][0],size[1]+20)],fill='#0d232d')
        d.line(pts,fill='#2c4952',width=2)
    for line in ground.transpose(1,0,2)[::3]:
        seg(line,'#1b3a45',.7)
    front=cos(row['pitch']);up=sin(row['pitch']);lr=sin(row['roll']);vert=cos(row['roll'])
    roll=np.array([[1.,0.,0.],[0.,vert,-lr],[0.,lr,vert]])
    pitch=np.array([[front,0.,-up],[0.,1.,0.],[up,0.,front]])
    rot=pitch@roll
    def body(x,y,z):return np.array([0.,0.,row['z']])+rot@np.array([x,y,z])
    def box(x,y,z,w,h,t,top,near,end):
        bottom=[body(x+i*w/2,y+j*h/2,z-t/2) for i,j in ((-1,-1),(1,-1),(1,1),(-1,1))]
        hi=[a+rot[:,2]*t for a in bottom]
        poly([bottom[0],bottom[1],hi[1],hi[0]],near,'#0a1720')
        poly([bottom[1],bottom[2],hi[2],hi[1]],end,'#0a1720')
        poly(hi,top,'#0a1720')
    def strut(a,b):
        seg([a,b],'#09171d',14);seg([a,b],'#c28143',10);seg([a+[0,0,.008],b+[0,0,.008]],'#ffd295',3)
        for p in (a,b):
            dot(p,8,'#d2dbda','#1b313c');dot(p,3,'#294550')
    def side(label,sign):
        hubs=[np.array([i,.29*sign,row['height_'+label+k]+.14]) for i,k in zip((.4,0,-.4),'fmr')]
        pivot=body(0,.238*sign,0.)
        hinge=(hubs[1]+hubs[2])*.5+[0,0,.10]
        for a,b in ((hubs[0],pivot),(pivot,hinge),(hinge,hubs[1]),(hinge,hubs[2])):strut(a,b)
        for h,k in zip(hubs[::-1],'rmf'):
            spin=row['theta_'+label+k];steer=row['steer_'+label+k]
            rim=np.array([cos(steer),sin(steer),0]);axis=np.array([-sin(steer),cos(steer),0])
            if np.dot(axis,[sa,-ca,0])<0:axis=-axis
            A=np.arange(37)*(2*pi/36)+spin
            disc=.14*(np.cos(A)[:,None]*rim-np.sin(A)[:,None]*[0,0,1])
            near=h+.045*axis;far=h-.045*axis
            poly(far+disc,'#273c49')
            for j in range(36):
                if cos(A[j])*(sa*rim[0]-ca*rim[1])*cos(elev)-sin(A[j])*sin(elev)>-.1:
                    poly([far+disc[j],near+disc[j],near+disc[j+1],far+disc[j+1]],
                         '#617480' if j%3==0 else '#374e5b')
            for radius,colour in [(1,'#162933'),(.90,'#455c66'),(.82,'#11232e'),(.64,'#89a1a9'),(.50,'#334957')]:
                poly(near+radius*disc,colour)
            for j in range(0,36,6):
                seg([near+.18*disc[j],near+.63*disc[j]],'#c7d2ce',4)
            poly(near+.245*disc,'#e6af64')
            dot(near,4,'#25313a')
    side('l',1)
    box(0,0,0,.6,.42,.2,'#c4d1d3','#657f8e','#8da3ae')
    box(0,0,.104,.57,.40,.022,'#e6eded','#b1c2c7','#94aab3')
    for ix in range(6):
        box(-.235+ix*.07,0,.12,.058,.345,.008,'#244651','#244651','#1d3542')
    for j in range(3):
        box(.298,(j-1)*.09,.015,.022,.065,.052,'#405360','#2a424b','#1b353e')
    # Illustrative sensor housings and mast carry no extra model mass.
    box(.18,0,.212,.042,.042,.22,'#bbcece','#6d8795','#adc6d3')
    box(.185,0,.337,.088,.21,.068,'#e0e6e5','#a8b5b9','#223d4c')
    for y in (-.059,.059):
        dot(body(.233,y,.337),8,'#071922','#849ea7');dot(body(.234,y,.337),3,MINT)
    box(-.15,0,.147,.10,.10,.05,'#ddaf63','#d18c4b','#f4b066')
    side('r',-1)
    return img.resize((744,442),Image.Resampling.BILINEAR)

@lru_cache(None)
def basemap(zoom):
    width,height=720,450
    left,bottom,span=(.5,10.,11.5) if zoom else (0.,.75,36.)
    Y,X=np.mgrid[0:height,0:width]
    x=left+span*X/width;y=bottom+span*(height-Y)/width
    i,j=np.floor(x).astype(int),np.floor(y).astype(int)
    dx,dy=x-i,y-j;z=MAP['z']
    A=((1-dy)*((1-dx)*z[j,i]+dx*z[j,i+1])+dy*((1-dx)*z[j+1,i]+dx*z[j+1,i+1]))
    u=(A-z.min())/(z.max()-z.min());gy,gx=np.gradient(A,width**-1*span)
    shade=np.clip(.55+1.8*gx-1.6*gy,.1,1)
    a=np.array([13,36,51]);b=np.array([83,136,143])
    rgb=a+(b-a)*u[:,:,None]*(.5+shade[:,:,None]*.65)
    n=A/(.05 if zoom else .20)
    rgb+=np.clip(1-abs(n-n.round())/.07,0,1)[:,:,None]*23
    image=Image.fromarray(np.uint8(np.clip(rgb,0,255)));d=ImageDraw.Draw(image,'RGBA')
    for i in range(0,37,1 if zoom else 5):
        xx=(i-left)*width/span;yy=height-(i-bottom)*width/span
        d.line((xx,0,xx,height),fill=(245,253,255,42))
        d.line((0,yy,width,yy),fill=(245,253,255,42))
    return image,left,bottom,span

def mapdraw(screen,clock,zoom):
    base,left,bottom,span=basemap(zoom)
    panel=base.copy();d=ImageDraw.Draw(panel,'RGBA')
    def xy(x,y):return (720*(x-left)/span,450-720*(y-bottom)/span)
    row,index=sample(DRIVE,clock)
    if not zoom:
        for x in range(3,37,5):
            for y in range(2,25,5):
                has_return=COUNT[5+(y-12)//5,6+(x-18)//5]>0
                circle(d,xy(x,y),6 if has_return else 3,GOLD if has_return else '#dde4db')
    for a,b in zip(PLAN,PLAN[1:]):
        for f in np.arange(0,1,.25):
            d.line([xy(*(a+f*(b-a))),xy(*(a+(f+.15)*(b-a)))],fill=INK,width=3)
    for point,label in ((PLAN[0],'START'),(PLAN[-1],'GOAL')):
        x,y=xy(*point)
        circle(d,(x,y),8,BG,INK,2)
        txt(d,max(31,x),y-26,label,15,INK,'b','m')
    path=[xy(x,y) for x,y in zip(DRIVE['x'][:index+1],DRIVE['y'][:index+1])]
    d.line(path,fill='#0d232a',width=8);d.line(path,fill=MINT,width=5)
    x,y=path[-1];r=row['yaw']
    circle(d,(x,y),17,BG,MINT,2)
    d.polygon([(x+n*cos(r+p),y-n*sin(r+p)) for n,p in [(13,0),(11,2.42),(6,pi),(11,-2.42)]],fill=MINT)
    length=2 if zoom else 5;L=length*720/span
    d.rectangle((16,390,52+L,436),fill=(6,19,27,205))
    d.line((33,421,33+L,421),fill=INK,width=3)
    txt(d,33,404,str(length)+' m',15,INK,'m')
    txt(d,686,24,'+Y',15,INK,'m','r')
    d.line((696,34,696,13),fill=INK,width=2);d.polygon([(692,17),(700,17),(696,9)],fill=INK)
    screen.paste(panel,(48,190))
    return row

def graph(d,x,y,w,h,series,times,limit,t):
    for u in [0,.5,1]:
        rule(d,x,y+h*(1-u),w);txt(d,x-11,y+h*(1-u),f'{u*limit:.2f}',15,MUTED,'m','r')
    for values,color in series:
        pts=[(x+w*k/times[-1],y+h*(1-max(0,v)/limit)) for k,v in zip(times,values) if k<=t]
        if len(pts)>1:d.line(pts,fill=color,width=3)
    d.line((x+w*t/times[-1],y,x+w*t/times[-1],y+h),fill=INK,width=1)

def frame_intro(im,d,p):
    r,_=sample(RIG,2.0+4*p)
    im.paste(rover(r,.24+.73*p,430),(505,125))
    txt(d,46,207,'SELENE 5.0',77,INK,'b')
    txt(d,49,305,'How far does a lunar',34,INK,'d')
    txt(d,49,351,'rover travel after a',34,INK,'d')
    txt(d,49,397,'stop command?',34,MINT,'d')
    rule(d,50,475,372)
    txt(d,49,514,'Six wheels   /   27.2 kg   /   1.62 m/s²',19,MUTED,'d')
    txt(d,50,633,'Synthetic obstacles     •     Recorded six-wheel model     •     Simulation only',19,MUTED)
    txt(d,1228,634,f'T + {r["t"]:05.2f} s',20,MINT,'m','r')

def frame_surface(im,d,p):
    title(d,'From laser altimetry to a local grid','NASA Goddard   /   LRO Lunar Orbiter Laser Altimeter   /   PGDA 78')
    mapdraw(im,0,False)
    txt(d,814,222,'South polar terrain',32,INK,'b')
    txt(d,814,272,'Site01   •   Tile 13',21,MINT,'m')
    metric(d,814,336,'Latitude','89.463° S')
    metric(d,814,378,'Native grid','5 m')
    metric(d,814,420,'Planning grid','1 m')
    rule(d,814,465,407)
    note(d,814,510,['Gold dots mark native cells with','laser returns. Interpolation adds','no measured wheel-scale detail.'])
    n=round(p*719)
    d.line((48+n,190,48+n,639),fill=GOLD,width=2)
    txt(d,48,666,'Elevation contours every 0.20 m   /   Projected axes   /   Dashed test route',17,MUTED)

def frame_map(im,d,p):
    title(d,'A turn on the lunar elevation grid','Site01   /   Tile 13   /   Offline sensor feedback   /   20 Hz recording')
    r=mapdraw(im,min(1,p*1.14)*DRIVE['t'][-1],True)
    txt(d,815,220,'Approach' if r['t']<28 else 'Turning' if r['t']<31 else 'Parked' if r['parked'] else 'Final leg',32,MINT,'b')
    for i,(k,v) in enumerate([('Mission time',f'{r["t"]:.2f} s'),('Distance',f'{r["path"]:.2f} m'),
                 ('Ground speed',f'{r["speed"]:.2f} m/s'),('Yaw',f'{degrees(r["yaw"]):.1f}°'),
                 ('Energy used',f'{.75-r["wh"]:.3f} Wh')]):
        metric(d,815,288+45*i,k,v)
    rule(d,815,508,407)
    note(d,815,551,['The controller follows the','estimated pose. The solid line','shows the simulated position.'],20)
    txt(d,49,667,'White dashes show the route. The green marker follows the recorded drive.',17,MUTED)

def frame_rig(im,d,p):
    title(d,'Six contact points shape the suspension','Synthetic bump course   /   Reduced dynamics   /   Quasi-static support')
    r,_=sample(RIG,p*16)
    im.paste(rover(r,.43+.3*sin(p*pi),423),(40,180))
    txt(d,814,216,'Wheel loads',28,INK,'b')
    for k,label in enumerate(['FRONT','MIDDLE','REAR']):
        y=272+43*k
        txt(d,1017,y,label,14,MUTED,'m','m')
        for side,sign,colour in [('l',-1,MINT),('r',1,GOLD)]:
            value=r['normal_'+side+label[0].lower()]
            x=1017+sign*46
            d.line((x,y,x+sign*value*8.4,y),fill=colour,width=10)
            txt(d,1017+sign*179,y,f'{value:.1f}',17,colour,'m','m')
    txt(d,815,410,'LEFT  /  N',15,MINT,'m');txt(d,1222,410,'RIGHT  /  N',15,GOLD,'m','r')
    rule(d,815,441,407)
    for k,(label,value) in enumerate([('Body roll',f'{degrees(r["roll"]):+.2f}°'),
                   ('Right bogie',f'{degrees(r["bogie_r"]):+.2f}°'),
                   ('Support margin',f'{r["margin"]*1000:.0f} mm')]):
        metric(d,815,483+k*45,label,value)
    txt(d,48,665,'Wheel angles, contact heights and body attitude come from the same 20 Hz recording.',17,MUTED)
    txt(d,1228,665,f'T + {r["t"]:05.2f} s',18,MINT,'m','r')


@lru_cache(None)
def stop_trace(name):
    """Rerun the recorded design point to recover the entire braking waveform."""
    terrain, duration, mu, h, yaw = CASES[name]
    rover=Rover(terrain, h=h, mu=mu)
    for _ in range(round(20*duration)):
        rover.step(.6, yaw)
    start=rover.path
    speed=[rover.speed]; distance=[0.]
    for _ in range(60):
        rover.step(0,0)
        speed.append(rover.speed); distance.append(rover.path-start)
    trial=next(v for v in TRIALS if v['case']==name and float(v['demand_mps'])==.6)
    np.testing.assert_allclose([speed[0],speed[-1],distance[-1]],
              [float(trial[k]) for k in ('speed_before_mps','end_speed_mps','braking_travel_m')],atol=2e-9)
    return np.array(speed),np.array(distance)


def frame_brake(im,d,p):
    title(d,'How much room does a stop require?','Three seconds after a zero command   /   0.60 m/s approach demand   /   Standard friction, μ = 0.64')
    t=round(min(p*1.36,1)*60)/20
    tm=np.arange(61)/20
    ix=round(t*20)
    a=stop_trace('cruise')[1];b=stop_trace('descent')[1]
    txt(d,100,218,'Distance after brake demand  (m)',21,INK,'d')
    graph(d,100,277,614,264,[(a,MINT),(b,GOLD)],tm,.4,t)
    for n in range(4):txt(d,100+n*614/3,566,str(n),16,MUTED,'m','m')
    txt(d,406,606,'Elapsed time  (s)',18,MUTED,'n','m')
    for v,y,label,c in [(a,226,'LEVEL GROUND',MINT),(b,377,'10° DESCENT',GOLD)]:
        txt(d,812,y,label,18,c,'m')
        txt(d,809,y+63,f'{v[ix]:.3f} m',51,c,'b')
        circle(d,(100+t*614/3,541-264*v[ix]/.4),6,c)
    rule(d,813,504,404)
    note(d,813,545,['The same drive command led to','different approach speeds.','The rover parked in both runs.'],19)
    txt(d,48,667,f'Approach speed   /   Flat {stop_trace("cruise")[0][0]:.3f} m/s     •     Downhill {stop_trace("descent")[0][0]:.3f} m/s',17,MUTED)


def frame_slide(im,d,p):
    title(d,'On loose ground the rover kept moving','10° descent   /   Friction coefficient μ = 0.08   /   The slope requires at least tan(10°) ≈ 0.176 for static hold')
    t=round(min(p*1.27,1)*60)/20
    ix=round(t*20)
    s,travel=stop_trace('low_grip_descent')
    txt(d,100,218,'Ground speed  (m/s)',21,INK,'d')
    graph(d,100,277,614,264,[(s,RED),(stop_trace('descent')[0],GOLD)],np.arange(61)/20,1.2,t)
    for n in range(4):txt(d,100+n*614/3,566,str(n),16,MUTED,'m','m')
    txt(d,406,606,'Seconds after brake demand',18,MUTED,'n','m')
    txt(d,811,226,'LOW GRIP',18,RED,'m')
    txt(d,809,287,f'{s[ix]:.2f} m/s',51,RED,'b')
    metric(d,812,371,'Distance travelled',f'{travel[ix]:.3f} m')
    metric(d,812,415,'Elapsed time',f'{t:.2f} s')
    rule(d,813,457,404)
    fail=sum(int(x['final_park'])==0 for x in TRIALS if x['case']=='low_grip_descent')
    assert fail==5
    note(d,812,502,[f'All {fail} low-grip descents failed', 'to hold. Verify actual motion', 'after issuing a brake command.'],21,INK)
    txt(d,48,666,'Low grip   μ = 0.08',18,RED,'d')
    txt(d,270,666,'Standard grip   μ = 0.64',18,GOLD,'d')
    txt(d,1228,666,'Synthetic contact model   /   No field calibration',17,MUTED,'n','r')


def frame_estimate(im,d,p):
    title(d,'How well did the rover know its position?','Noisy encoders and gyro   /   Simulated landmark fixes every 0.5 s   /   Site01, tile 13')
    err=np.hypot(DRIVE['est_x']-DRIVE['x'],DRIVE['est_y']-DRIVE['y'])
    valid=np.isfinite(err)
    t=max(.5,min(1,p*1.15)*DRIVE['t'][-1])
    r,index=sample(DRIVE,t)
    txt(d,100,218,'Position error  (m)',21,INK,'d')
    graph(d,100,277,614,264,[(err[valid],MINT)],DRIVE['t'][valid],.06,t)
    for n in range(0,41,10):txt(d,100+n*614/DRIVE['t'][-1],566,str(n),16,MUTED,'m','m')
    txt(d,408,606,'Mission time  (s)',18,MUTED,'n','m')
    txt(d,812,225,'FULL DRIVE',18,MINT,'m')
    txt(d,809,287,f'{np.sqrt(np.nanmean(err**2))*1e3:.1f} mm',51,MINT,'b')
    txt(d,813,346,'Root mean square error',20,MUTED)
    metric(d,813,408,'Peak error',f'{np.nanmax(err)*1e3:.1f} mm')
    metric(d,813,451,'Valid estimates',f'{valid.sum()} / {len(err)}')
    rule(d,813,496,403)
    note(d,813,540,['The estimator waited nine ticks','for a fix. We scored its output','against the simulated position.'],19)
    txt(d,48,666,'These values describe one simulated drive with synthetic landmarks.',17,MUTED)
    txt(d,1228,666,f'T + {r["t"]:05.2f} s',17,MINT,'m','r')


def frame_search(im,d,p):
    title(d,'Fewer expansions still took more time','21 simulated closures on two development sites   /   Matching optimal costs   /   Python implementations')
    stats=PLANNER['closure']
    txt(d,250,237,'Expanded cells across 21 closures',21,INK,'d')
    txt(d,786,237,'Median elapsed time per search',21,INK,'d')
    for k,(name,label,c) in enumerate([('dijkstra','Dijkstra',BLUE),('astar','A*',MINT),('lpa','LPA*',GOLD)]):
        y=308+97*k
        txt(d,51,y,label,26,c,'b')
        for x,w,mx,key in [(250,302,15000,'expanded_total'),(786,278,1500,'median_wall_us')]:
            value=stats[name][key]
            d.rectangle((x,y-10,x+w,y+10),fill=DARK)
            d.rectangle((x,y-10,x+w*value/mx*min(1,p*4),y+10),fill=c)
            txt(d,x+w+22,y,f'{value:,}' if x==250 else f'{value/1e3:.3f} ms',19,c,'m')
    rule(d,50,573,1170)
    txt(d,49,613,'LPA* reused earlier work. In this implementation, updating its search state was costly.',23,INK,'d')
    txt(d,48,666,'Each method ran five times per closure. Timing is specific to this machine and implementation.',17,MUTED)


def frame_fault(im,d,p):
    title(d,'When communication fails, who brakes?','Offline integration   /   C++ command supervisor   /   Six-wheel Python plant   /   Five seeds per case')
    txt(d,51,228,'Injected fault',21,INK,'d')
    txt(d,342,228,'Longest delay to a zero command',21,INK,'d')
    vals=[]
    for i,(key,label) in enumerate([('lost_command','Lost command'),('imu_loss','IMU dropout'),
                     ('bad_scan','Invalid scan'),('delayed','Stale command'),('low_battery','Low battery')]):
        rows=[v for v in FAULTS if v['case']==key]
        vmax=max(int(v['delay_to_zero_sim_ms']) for v in rows)
        vals.extend(rows)
        y=298+61*i
        txt(d,51,y,label,21,INK,'n')
        d.line((345,y,600,y),fill=LINE,width=2)
        right=345+vmax*1.275*min(1,p*3)
        d.line((345,y,right,y),fill=MINT,width=5)
        circle(d,(right,y),7,MINT)
        txt(d,742,y,f'{vmax} ms',19,MINT,'m','r')
    assert len(vals)==25 and all(float(r['final_mps'])==0 for r in vals)
    txt(d,818,255,'25 / 25',61,MINT,'b')
    txt(d,820,322,'fault cases ended at rest',22,INK,'d')
    rule(d,820,377,395)
    note(d,820,422,['The other five runs reached the','goal without an injected fault.','','These are simulation times.','ROS 2 transport timing remains','unmeasured in this experiment.'],19)
    txt(d,49,665,'A zero command can precede a full stop. The test checks both events.',17,MUTED)


def frame_close(im,d,p):
    r,_=sample(RIG,9.+7*p)
    im.paste(rover(r,.75-.44*p,398),(514,145))
    txt(d,49,151,'What the trials showed',37,INK,'b')
    n=sum(int(v['final_park']) for v in TRIALS)
    txt(d,47,251,f'{n} / {len(TRIALS)}',67,MINT,'b')
    txt(d,50,321,'controlled runs parked',24,MUTED,'d')
    rule(d,51,366,400)
    note(d,51,416,['The five failures occurred on','low-grip descents. A safe design','must detect continued motion','and avoid infeasible slopes.'],22,INK)
    txt(d,49,623,'Reduced dynamics   /   Software simulation   /   No hardware validation',19,MUTED)
    txt(d,49,663,'Data   •   NASA GSFC LRO/LOLA, Barker et al. (2021)      |      Evidence   •   documentation/evidence/v5',17,MUTED)


SCENES=[
    ('intro',8,6,'The braking question',frame_intro),
    ('surface',13,6,'Terrain evidence',frame_surface),
    ('search',13,0,'Route planning',frame_search),
    ('map',18,10,'Mission replay',frame_map),
    ('estimate',13,0,'Position estimates',frame_estimate),
    ('rig',16,9,'Suspension replay',frame_rig),
    ('brake',14,8,'Braking distance',frame_brake),
    ('slide',14,8,'Failed stops',frame_slide),
    ('fault',14,7,'Fault injection',frame_fault),
    ('close',9,6,'Engineering limits',frame_close),
]


def frame(scene,t,duration,index,count,elapsed,length):
    name,_,_,label,draw=scene
    im=Image.new('RGB',(1280,720),BG)
    d=ImageDraw.Draw(im)
    draw(im,d,t/(duration*FPS-1))
    txt(d,48,35,'SELENE   /   05',17,MINT,'b')
    txt(d,225,35,label,17,INK,'d')
    txt(d,1232,35,f'{index+1:02d}   /   {count:02d}',17,MUTED,'m','r')
    rule(d,48,63,1184)
    d.line((0,716,1280,716),fill=LINE,width=5)
    d.line((0,716,1280*(elapsed+1)/(length*FPS),716),fill=MINT,width=5)
    return im


def render(short,preview):
    col=2 if short else 1
    scenes=[s for s in SCENES if s[col]]
    duration=sum(s[col] for s in scenes)
    assert duration==(60 if short else 132)
    out=DOC/('selene5-short.mp4' if short else 'selene5-demo.mp4')
    stills=DOC/'stills5'
    stills.mkdir(parents=True,exist_ok=True)
    PRE.mkdir(parents=True,exist_ok=True)
    samples={}
    def frames():
        elapsed=0
        for i,s in enumerate(scenes):
            start=elapsed
            key=s[0]
            print(out.name,key,start/FPS,flush=True)
            elapsed+=s[col]*FPS
            target=int(s[col]*FPS*dict(rig=.38,brake=.90,slide=.92,estimate=.94,map=.82).get(key,.58))
            samples[start+target]=PRE/(out.stem+'-'+key+'.png')
            for n in [target] if preview else range(s[col]*FPS):
                image=frame(s,n,s[col],i,len(scenes),start+n,duration)
                if n==target and not short:
                    image.save(stills/(key+'.png'))
                yield image
    if preview:
        for _ in frames():pass
    else:
        save(out,frames(),duration*FPS,samples,ms=1000//FPS)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--preview',action='store_true',help='Only export one original PNG per chapter')
    parser.add_argument('--film',choices=['short','demo','both'],default='both')
    args=parser.parse_args()
    for short in (False,True):
        if args.film in ('both','short' if short else 'demo'):
            render(short,args.preview)
