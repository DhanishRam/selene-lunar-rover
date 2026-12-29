"""Regenerate documentation/SELENE5-report.pdf. Python 3, NumPy and ReportLab 4."""
import csv
import os
import json
from statistics import median
import numpy as np
import native5 as nt
from pathlib import Path
from math import atan2, sin, cos
from reportlab.pdfbase import pdfmetrics as pm
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor
from reportlab.lib.pagesizes import A4
from reportlab.lib.utils import simpleSplit, ImageReader
from lunar import support

DOC=Path(__file__).resolve().parents[1]/'documentation'
DATA=DOC/'evidence/v5'
def rows(f):
    with (DATA/f).open(newline='') as stream:
        return list(csv.DictReader(stream))
def obj(f):
    return json.loads((DATA/f).read_text())
trials=rows('nav-trials.csv')
summary=obj('nav-summary.json')
physics=rows('physics-runs.csv')
planner=obj('planner-summary.json')
quality=obj('planner-analysis.json')['support']
assert len(trials)==1200 and len(physics)==60 and planner['mismatches']==0
assert sum(r['outcome']=='arrived' for r in trials)==1046
assert sum(r['outcome']=='no-launch' for r in trials)==154
assert all(r['planned_m']=='32' for r in trials if r['site']!='synthetic' and r['ticks']!='0')
assert sum(int(r['final_park']) for r in physics)==55
assert sum(v['occupied'] for v in quality.values())==1304
assert summary['heldout']['grade']['slip']['tree']['n']==5858
W,H=A4
L=42
R=W-L
A=R-L
ink='#102A37'; deep='#102B39'; dark='#103541'; muted='#465E67'
teal='#006F68'; sea='#008275'; light='#D9EDE8'; warm='#B15024'
orange='#FFB470'; mint='#69E8C6'; white='#FFFFFF'; pale='#F0F5F4'; edge='#C6D6D6'
reg='Helvetica';bold='Helvetica-Bold';demi=bold;mono='Courier'
font=Path('/System/Library/Fonts/Avenir Next.ttc')
if font.exists():
    for name,i in (('Body',7),('Bold',0),('Demi',2)):
        pm.registerFont(TTFont(name,str(font),subfontIndex=i))
    reg,bold,demi='Body','Bold','Demi'
    pm.registerFont(TTFont('Mono','/System/Library/Fonts/Menlo.ttc',subfontIndex=0))
    mono='Mono'
os.environ.setdefault('SOURCE_DATE_EPOCH','1798502400')  # Study edition, 29 Dec 2026 UTC
pdf=Canvas(str(DOC/'SELENE5-report.pdf'),pagesize=A4,pageCompression=1,invariant=1)
pdf.setTitle('SELENE 5.0 | When does slope-aware navigation help?')
pdf.setAuthor('SELENE engineering project')
pdf.setCreator('SELENE 5 | tools/report5.py')
pdf.setSubject('Portable and MATLAB rover studies, Simscape Multibody braking and local ROS 2 tests')

def txt(x,y,s,n=10,font=reg,color=ink,align='l'):
    pdf.setFont(font,n)
    pdf.setFillColor(HexColor(color))
    {'l':pdf.drawString,'r':pdf.drawRightString,'c':pdf.drawCentredString}[align](x,H-y,str(s))

def line(x,y,X,Y,col=edge,lw=.65):
    pdf.setLineWidth(lw)
    pdf.setStrokeColor(HexColor(col))
    pdf.line(x,H-y,X,H-Y)

def rect(x,y,w,h,col):
    pdf.setFillColor(HexColor(col))
    pdf.rect(x,H-y-h,w,h,stroke=0,fill=1)

def dot(x,y,r,col):
    pdf.setFillColor(HexColor(col))
    pdf.circle(x,H-y,r,fill=1,stroke=0)

def poly(points,col,fill=False,lw=.9):
    p=pdf.beginPath()
    p.moveTo(points[0][0],H-points[0][1])
    for x,y in points[1:]:
        p.lineTo(x,H-y)
    if fill:p.close()
    pdf.setLineWidth(lw)
    pdf.setStrokeColor(HexColor(col));pdf.setFillColor(HexColor(col))
    pdf.drawPath(p,stroke=int(not fill),fill=int(fill))

def arrow(x,y,X,Y):
    theta=atan2(Y-y,X-x)
    line(x,y,X,Y,teal,1.25)
    poly([(X,Y)]+[(X-6*cos(theta+a),Y-6*sin(theta+a)) for a in (-.45,.45)],teal,True)

def para(y,s,n=11.1,ld=16,x=L,width=A,font=reg,col=ink,limit=None):
    lines=simpleSplit(s,font,n,width)
    for i,t in enumerate(lines):
        txt(x,y+i*ld,t,n,font,col)
    end=y+(len(lines)-1)*ld
    if limit and end>limit:
        print('Overflow',pg,round(end-limit,1),s[:34])
    return end

def label(y,s,x=L,c=teal):
    txt(x,y,s,9,mono,c)

def head(y,s):
    txt(L,y,s,15,demi)

def page(k,name,title='',intro=''):
    global pg
    pg=k
    pdf.bookmarkPage('P'+str(k));pdf.addOutlineEntry(name,'P'+str(k))
    if k>1:
        label(35,'SELENE  5.0    /    '+name.upper())
        section='PORTABLE STUDY' if k<7 else 'MATLAB R2026b' if k<11 else 'RESEARCH NOTES'
        txt(R,35,section+'      %02d / 13'%k,8.6,mono,muted,'r')
        line(L,47,R,47)
        n=24
        while pm.stringWidth(title,bold,n)>A:n-=.25
        txt(L,88,title,n,bold)
        para(117,intro,11.8,16.5,font=demi,col=teal,limit=158)
    line(L,796,R,796)
    txt(L,813,'ROVER AUTONOMY     /     SIMULATION EVIDENCE     /     29 DEC 2026',8.2,mono,muted)
    txt(R,813,'%02d'%k,9.5,bold,teal,'r')

def table(y,cols,heads,body,h=25,sz=10.4,align=None):
    assert abs(sum(cols)-A)<.01
    align=align or ('l'+'r'*(len(cols)-1))
    for i,row in enumerate([heads]+body):
        x=L
        yy=y+i*h
        rect(L,yy,A,h,deep if not i else pale if i%2==0 else white)
        for j,(word,w) in enumerate(zip(row,cols)):
            font=demi if j==0 or not i else reg
            size=sz if i else sz-.7
            if pm.stringWidth(str(word),font,size)>w-11:
                print('Wide cell',pg,word,pm.stringWidth(str(word),font,size),w)
            txt(x+(6 if align[j]=='l' else w-6),yy+.5*h+size*.34,word,size,font,
                white if not i else ink,align[j])
            x+=w
    line(L,y+(len(body)+1)*h,R,y+(len(body)+1)*h)
    return y+(len(body)+1)*h

def note(y,s,h):
    rect(L,y,A,h,pale);rect(L,y,2.5,h,sea)
    para(y+19,s,10.4,14,L+13,A-25,demi,ink,y+h-8)

def tformat(x,n=2):
    return f'{x:.{n}f}'

# 1. Cover and abstract. Perspective lattice uses only archived native elevations.
page(1,'Findings')
rect(0,0,W,448,deep)
label(39,'SELENE  5.0     /     TECHNICAL RESEARCH REPORT',c=mint)
txt(L,102,'When does slope-aware',33,bold,white)
txt(L,143,'navigation help?',33,bold,white)
txt(L,177,'Rover simulation on synthetic and NASA terrain in Python and MATLAB',12,demi,'#BFDAD9')
z=support('Site01',13)['z']
def proj(i,j,h):
    return L+3+30*i+14*j,336+4*i-9*j-10*(h-1943)
for j in reversed(range(11)):
    pts=[proj(i,j,h) for i,h in enumerate(z[j])]
    poly(pts+[(pts[-1][0],418),(pts[0][0],418)],dark,True)
    poly(pts,mint if j==5 else '#68A4A6',False,2.0 if j==5 else .88)
    if j:
        for i,pt in enumerate(pts):
            x,y=proj(i,j-1,z[j-1,i])
            line(*pt,x,y,'#55868E',.5)
for i in (0,6,12):
    dot(*proj(i,5,z[5,i]),2.2,orange)
txt(L,432,'CONNECTING RIDGE    /    WINDOW 13    /    5 m GRID    /    VERTICAL RELIEF EXAGGERATED',8.2,mono,white)
label(481,'PORTABLE STUDY    /    1,200 ASSIGNMENTS')
para(512,'On synthetic terrain, the grade-aware policy reduced average peak pitch by 1.68° and roll by 1.69°. It also took 10.12 seconds longer and used 6.0% more energy per completed drive.',14.1,20,font=demi,limit=575)
para(609,'That tilt benefit did not carry over to the two held-out lunar regions. Both policies reached 22 of 50 destinations. The other 28 failed the endpoint check before launch. Every accepted lunar route was straight, leaving speed as the main difference between policies.',11.5,16.6,limit=669)
line(L,697,R,697)
for i,(value,what) in enumerate([('600','portable map pairs'),('1,046','portable arrivals'),('416','MATLAB assignments')]):
    x=L+i*(A/3)
    txt(x,738,value,25,bold,teal)
    txt(x,759,what,10.7,demi,muted)
pdf.showPage()

# 2. Native occupancy, uncertainty and exclusion outcomes.
page(2,'Terrain evidence','Which destinations were accessible?',
     'The NASA maps supply elevations. Slope, roughness and rover clearance determine whether the simulator permits launch.')
label(178,'FIGURE 1    /    DISPATCH DECISIONS BY WINDOW')
names=('Connecting ridge','Shackleton rim','Mons Mouton','Malapert massif')
for i,site in enumerate(('Site01','Site04','Site20','Site23')):
    x=L+i*(A-102)/3
    txt(x+51,206,names[i],10.4,demi,ink,'c')
    q=sorted([e for e in trials if e['site']==site and e['policy']=='grade'],key=lambda r:int(r['tile']))
    for j,r in enumerate(q):
        xx=x+(j%5)*21; yy=219+(j//5)*21
        yes=r['outcome']=='arrived'
        rect(xx,yy,18,18,sea if yes else '#E2EBEA')
        txt(xx+9,yy+12.2,str(j+1),8.1,mono,white if yes else muted,'c')
    txt(x+51,345,str(sum(r['outcome']=='arrived' for r in q))+' / 25',13,bold,teal,'c')
    txt(x+51,362,'Development' if i<2 else 'Held out',9.4,demi,muted,'c')
line(L+255,194,L+255,365)
rect(L,382,8,8,sea);txt(L+14,390,'Arrived',9.5,demi)
rect(L+79,382,8,8,'#E2EBEA');txt(L+93,390,'Excluded endpoint',9.5,demi)
txt(R,390,'Both policies produced identical dispatch decisions.',9.3,reg,muted,'r')
para(414,'The windows sample separate locations at each site. IDs follow raster order. Site 20 uses the name Mons Mouton for the area previously known as Leibnitz Beta [3].',9.7,13.5,col=muted,limit=444)
head(474,'The 1 m planning grid adds no measured detail')
para(498,'NASA’s Lunar Orbiter Laser Altimeter (LOLA) product provides a 5 m elevation model [1, 2]. Across the 100 buffered windows, only 1,304 of 14,300 cells contained a laser return. The median published RMS height uncertainty was 0.435 m. Interpolation fills most of the grid.',limit=550)
para(575,'Each window spans 13 × 11 cells. The pipeline fits planes to 3 × 3 neighbourhoods, then interpolates height, gradient and detrended roughness over 36 × 24 m. The south polar stereographic projection uses a lunar radius of 1,737,400 m.',limit=640)
note(662,'The rover’s 0.14 m wheel radius is small compared with a 5 m cell. The model cannot identify wheel-scale rocks, measure traction or establish landing safety. Simulated hazards and slip schedules are separate inputs.',72)
para(759,'Source files and checksums are in data/lunar. See LUNAR5.md for projections, quality layers and usage terms.',9.3,12,col=muted,limit=778)
pdf.showPage()

# 3. Model and information flow.
page(3,'Experimental design','Two policies share one sensor loop',
     'The experiment holds map, vehicle, budget and tick-indexed noise fixed within each pair. It changes the route cost and the speed cap together.')
label(177,'FIGURE 2    /    PORTABLE NAVIGATION LOOP AT 20 Hz')
nodes=[(L,200,'Prior survey','Elevation and exclusions'),(L+181,200,'A* and guidance','Route and speed cap'),(L+362,200,'Planar rover','Wheel rates and energy'),
       (L+362,313,'Simulated sensors','Encoders, IMU and fixes'),(L+181,313,'Pose estimate','Odometry and corrections'),(L,313,'Detector replay','Fixed rule and tree')]
for i,(x,y,a,b) in enumerate(nodes):
    rect(x,y,149,55,deep if i in (1,2) else pale)
    txt(x+74.5,y+23,a,11.2,demi,white if i in (1,2) else ink,'c')
    txt(x+74.5,y+40,b,9.2,reg,light if i in (1,2) else muted,'c')
for a in (L,L+181):
    arrow(a+149,227,a+180,227)
    arrow(a+181,340,a+150,340)
arrow(L+436,255,L+436,312);arrow(L+255,313,L+255,256)
txt(L+245,288,'Estimated pose',9.3,demi,teal,'r')
txt(L+425,288,'Sampled state',9.3,demi,teal,'r')
para(389,'Guidance uses sensor readings and a prior map. The detector scores sensor histories offline. Simulator truth supplies slip labels, final error and clearance checks.',9.7,13.5,col=muted,limit=415)
head(450,'From a surveyed patch to a drive')
para(473,'The planner excludes boundaries, missing data, slopes of at least 15° and local roughness of at least 1 m. It adds a one-cell margin before checking the route from (2, 12) to (34, 12) m. Of 500 synthetic maps, seven had a blocked endpoint and twelve lacked a connected path.',limit=533)
para(555,'Distance search charges one unit per metre. Grade search adds 0.9 times gradient magnitude, 0.35 times roughness in metres and uphill work divided by 18 J. It reduces the 0.66 m/s speed cap by up to 40%. Both use four neighbours and a Manhattan lower bound.',limit=611)
para(629,'The estimator integrates wheel and gyro readings, applying 68% of each new position innovation at 2 Hz after the initial fix. Charge, stale pose and the 165 s deadline can stop the vehicle. An 8 W idle load makes additional travel time costly even on level ground.',limit=691)
note(704,'Arrival requires a stop within 1 m, at least 10% of the 0.75 Wh budget remaining and no contact, tip or boundary violation. Of 1,200 assignments, 1,046 arrived and 154 never launched. None ended in a protective stop, timeout or unsafe outcome.',68)
pdf.showPage()

# 4. Paired estimates and actual point-level variation.
page(4,'Paired results','Lower tilt came at an energy cost',
     'Across 481 completed synthetic pairs, the grade policy reduced peak pitch on 385 maps. It used less energy on just 72.')
label(173,'FIGURE 3    /    CHANGE ON EACH SYNTHETIC MAP')
x0=79;y0=200;cn=278;ch=176
X=lambda v:x0+(v+9)*cn/13
Y=lambda v:y0+ch*(.10-v)/.18
rect(x0,y0,cn,ch,pale)
for v in (-9,-6,-3,0,3):
    line(X(v),y0,X(v),y0+ch,muted if v==0 else edge)
    txt(X(v),393,str(v),8.6,mono,muted,'c')
for v in (-.08,-.04,0,.04,.08):
    line(x0,Y(v),x0+cn,Y(v),muted if v==0 else edge)
    txt(x0-6,Y(v)+3,f'{v:.2f}',8.3,mono,muted,'r')
txt(x0,193,'Battery change (Wh)',9,demi,muted)
txt(x0+cn/2,411,'Change in peak pitch (°)',9,demi,muted,'c')
da={r['seed']:r for r in trials if r['site']=='synthetic' and r['policy']=='distance' and r['outcome']=='arrived'}
pairs=[(da[r['seed']],r) for r in trials if r['site']=='synthetic' and r['policy']=='grade' and r['outcome']=='arrived']
assert len(pairs)==481
for a,b in pairs:
    dx=float(b['pitch_deg'])-float(a['pitch_deg']);dy=float(b['Wh'])-float(a['Wh'])
    dot(X(dx),Y(dy),1.25,teal if dy<0 else warm)
xx=378
txt(xx,213,'Reading the plot',12.1,demi)
para(237,'Each point is one paired drive. Left of zero, peak pitch fell. Above zero, battery use rose.',10.5,14.5,xx,R-xx,limit=302)
dot(xx+4,317,3,warm);txt(xx+15,320,'Higher or equal Wh',9.8,demi)
dot(xx+4,340,3,teal);txt(xx+15,343,'Lower Wh',9.8,demi)
para(368,'All changes subtract distance policy from grade policy.',10.3,14,xx,R-xx,col=muted,limit=402)
head(449,'Table 1. Mean outcomes on common arrivals')
label(471,'SYNTHETIC    /    481 PAIRS',L);label(471,'HELD OUT    /    22 PAIRS',R-140)
data=[]
for m,name,n,k in [('seconds','Time (s)',2,1),('Wh','Energy (Wh)',4,1),('pitch_deg','Peak pitch (°)',2,1),
                    ('roll_deg','Peak roll (°)',2,1),('rmse_m','RMSE (cm)',2,100)]:
    s=summary['synthetic']['paired'][m];h=summary['heldout']['paired'][m]
    low,high=s['paired_bootstrap95']
    data.append([name,tformat(s['distance']*k,n),tformat(s['grade']*k,n),
                 f'{low*k:+.{n}f} to {high*k:+.{n}f}',tformat(h['distance']*k,n),tformat(h['grade']*k,n)])
table(481,[96,69,57,A-96-69-57-68-57,68,57],['Metric','Distance','Grade','95% interval for change','Distance','Grade'],data,h=23.5,sz=10.1)
para(644,'The 95% intervals use 5,000 paired map resamples with replacement, seed 20261228. They describe changes conditional on common synthetic arrivals. RMSE is the mean of the drives’ root-mean-square position errors. Two held-out regions support descriptive results only.',10,14,col=muted,limit=700)
note(710,'Held-out energy use rose by 15.3%. Mean peak pitch changed by less than 0.01°. More time for landmark updates may help explain the smaller position errors.',59)
pdf.showPage()

# 5. Raw confusion matrix and separate safety scenarios.
page(5,'Slip and faults','The fixed rule led on held-out F1',
     'The guarded tree detected all 152 positive windows. It also raised 28 false alarms. The preferred detector depends on the operational cost of a missed slip.')
label(177,'TABLE 2    /    HELD-OUT GRADE POLICY    /    5,858 WINDOWS FROM 22 DRIVES')
data=[]
for m,title in [('fixed','Fixed deficit'),('tree','Raw tree'),('guarded','Guarded tree')]:
    d=summary['heldout']['grade']['slip'][m]
    data.append([title]+[f'{d[k]:,}' for k in ('tp','fp','fn','tn')]+[tformat(d[k],3) for k in ('precision','recall','F1')])
table(191,[110,43,43,43,58,78,67,A-442],['Method','TP','FP','FN','TN','Precision','Recall','F1'],data,27)
para(320,'TP and TN count true positives and negatives. FP and FN count false positives and negatives. F1 is the harmonic mean of precision and recall. Consecutive decisions share observations.',9.7,13.5,col=muted,limit=353)
para(378,'A positive label requires at least 20% imposed loss and a mean absolute centre rim speed above 0.15 m/s. The detector samples every 0.25 s over up to 0.50 s of history. Even-numbered seeds add 38 percentage points of simulated slip from 8 to 11 s.',limit=436)
para(458,'The fixed rule compares wheel speed with integrated acceleration. Gravity compensation and a threshold close to the label definition favour that rule. The guarded tree adds onset detection and holds alerts for 0.8 s. On synthetic grade drives the raw tree led narrowly, with F1 of 0.940 against 0.937 for the fixed rule.',limit=520)
head(550,'Separate fault trials produced 90 protective stops')
table(567,[194,82,82,A-358],['Condition','Synthetic','Lunar grid','Outcome'],[
    ['Baseline schedule',20,10,'30 arrivals'],
    ['Additional slip',20,10,'30 arrivals'],
    ['Landmark blackout',20,10,'30 protective stops'],
    ['Command loss',20,10,'30 protective stops'],
    ['Low initial charge',20,10,'30 protective stops']],22.8,10.2,'lrrl')
para(727,'Both policies ran on ten additional synthetic maps and five sensor seeds at Connecting ridge window 13. All 150 drove. These repetitions are excluded from the primary results. Command loss here is an injected stop event. The communication tests are separate.',10.4,14.3,col=muted,limit=776)
pdf.showPage()

# 6. Planning benchmark and dynamic danger.
page(6,'Independent checks','Fewer expansions, longer search time',
     'After a cell closure, Lifelong Planning A* expanded 29.5% fewer states than A*. On these small graphs, its median wall time was more than three times as long.')
label(178,'TABLE 3    /    21 ARTIFICIAL CLOSURES ON DEVELOPMENT WINDOWS')
data=[]
for k,n in [('dijkstra','Dijkstra'),('astar','A*'),('lpa','Lifelong Planning A*')]:
    r=planner['closure'][k]
    data.append([n,f"{r['expanded_total']:,}",tformat(r['median_wall_us']/1000,3),tformat(r['median_cpu_us']/1000,3)])
table(191,[164,100,126,A-390],['Planner','Expansions','Median wall (ms)','Median CPU (ms)'],data,24.8)
para(313,'This point-agent test omitted rover inflation. Of 50 initial windows, 21 had a route. Each route received one closure and one reopening. All three planners agreed on reachability and cost over 92 stages and five repeats. Expansion totals use one pass. Timings pool all five. The incremental method retained search state within a repeat [4].',10.7,14.7,limit=367)
head(399,'Downhill braking depends on available grip')
label(422,'FIGURE 4    /    DISTANCE AFTER A ZERO-SPEED REQUEST')
X=lambda v:L+32+210*(v-.4)/.4
Y=lambda v:591-144*v/.6
for g in (0,.2,.4,.6):
    line(X(.4),Y(g),X(.8),Y(g))
    txt(X(.4)-6,Y(g)+3,f'{g:.1f}',8.5,mono,muted,'r')
for g in (.4,.5,.6,.7,.8):
    txt(X(g),607,f'{g:.1f}',8.5,mono,muted,'c')
txt(X(.6),623,'Requested speed (m/s)',9.4,demi,muted,'c')
txt(L+3,439,'Travel (m)',8.6,demi,muted)
for k,colour,name in [('brake',teal,'Level'),('descent',warm,'10° descent')]:
    pts=[(X(float(r['demand_mps'])),Y(float(r['braking_travel_m']))) for r in physics if r['case']==k]
    poly(pts,colour,lw=1.8)
    for x,y in pts:dot(x,y,2.8,colour)
    txt(pts[2][0]-6,pts[2][1]-10,name,9.4,demi,colour,'r')
xx=L+271
para(458,'The reduced six-wheel model parked in 55 of 60 trials. All five low-grip descents failed to hold. Friction of 0.08 falls below the static requirement of tan(10°), about 0.176.',10.6,14.8,xx,R-xx,limit=530)
para(550,'At a 0.60 m/s demand, nominal braking took 0.182 m on level ground and 0.332 m downhill. With poor grip the rover still travelled at 1.06 m/s after three seconds.',10.6,14.8,xx,R-xx,limit=625)
para(656,'The reduced solver integrates planar motion and wheel rotation with quasi-static support at six contacts. A 27.2 kg vehicle, 1.62 m/s² gravity and a 2.5 ms integration step define the nominal case. A separate soil sensitivity model follows Li and Bingham [5].',10.6,15,limit=706)
note(720,'The figure excludes failed stops. Their final speeds ranged from 0.916 to 1.198 m/s. A safe-stop test must check motion after braking.',53)
pdf.showPage()

# 7. Native MATLAB missions. Reuse the audited data loader and cluster contrasts.
native=nt.load(DATA)
raw=native['paired']
matched=[(raw[4,'synthetic',seed,'light',scene,d],raw[5,'synthetic',seed,'light',scene,d])
         for scene in nt.SCENARIOS for d in nt.DETECTORS for seed in nt.SEEDS]
lunar_pairs=[(native['lunar'][5,site,t,'light','nominal','rule'],
              native['contact'][5,site,t,'six','nominal','rule'])
             for site in nt.SITES for t in range(1,26)]
assert sum(map(len,native.values()))==416
assert nt.counts(matched)==[100,96,4,0,0] and nt.counts(lunar_pairs)==[100,42,0,0,58]
assert {r['tile'] for _,r in matched if not nt.success(r)}=={9318,9321}
assert nt.tally(native['faults'].values())==[16,7,0,9,0,0,0,0]
assert all(r['outcome']=='noLaunch' for pair in lunar_pairs for r in pair if not nt.success(r))
draws=np.random.default_rng(nt.RNG_SEED).integers(len(nt.SEEDS),size=(nt.DRAW_COUNT,len(nt.SEEDS)))
page(7,'Native missions','Four early stops on two maps',
     'The MATLAB campaign ran 416 assignments. On the 100 synthetic comparisons, v4 arrived every time. The v5 tilt check stopped four drives during combined faults.')
label(170,'TABLE 4    /    SYNTHETIC MISSIONS    /    MATLAB LIGHT MODEL')
table(183,[122,42,63,63,67,A-357],['Measure','Pairs','v4','v5','Change','95% interval'],
      [r[:-1] for r in nt.contrasts(matched,draws)],22.7,10.2)
para(362,'Each of 25 seeds has two scenarios and two detector settings. The 5,000 bootstrap draws resample whole seeds. Change means v5 minus v4. Success changes use percentage points. Travel statistics include only joint successes.',9.8,13.4,col=muted,limit=399)
para(426,'Both detector settings stopped on seeds 9318 and 9321. Peak roll reached 23.24° to 23.83°, above the 23° limit. The v4 export lacks comparable tilt data. Its arrivals alone cannot establish safe passage. The v5 comparison changes the route cost, speed limit and sensor checks together.',10.8,15.2,limit=480)
head(513,'The two lunar profiles reached the same 42 goals')
para(536,'Both profiles refused 58 of 100 launches. The six-contact profile combined a lower speed setting with a longer deadline, different braking and a parking check. It used 0.0537 Wh more per shared arrival.',10.7,14.6,limit=578)
metrics=list(nt.contrasts(lunar_pairs))
table(584,[170,104,103,A-377],['Shared arrivals','Light','Six contacts','Change'],
      [r[:1]+r[2:] for r in metrics[1:] if r[0]!='Path (m)'],21.5,10.3)
note(708,'The other 16 runs tested faults on one development window. Seven arrived and nine aborted. Under combined faults, the six-contact rover stopped on gyro disagreement. The light rover arrived. See NATIVE5.md for every outcome.',67)
pdf.showPage()

# 8. Separate level-plane Simscape Multibody tests, including the failed first sweep.
early=rows('bench-early.csv');revised=rows('simscape.csv');fine=rows('bench-fine.csv')
passed=lambda rr:sum(int(r['passed']) for r in rr)
assert len(early)==len(revised)==50 and (passed(early),passed(revised),passed(fine))==(0,50,5)
assert len({(r['targetRadSec'],r['steeringRad']) for r in revised})==50
assert [(r['targetRadSec'],r['steeringRad']) for r in revised]==[(r['targetRadSec'],r['steeringRad']) for r in early]
assert all(rows('check-'+name+'.csv')[0]['passed']=='1' for name in ['multibody','simulink','dds','dashboard'])
page(8,'Simscape Multibody','Settling time changed the verdict',
     'All 50 original cases failed. Repeating the same speed and steering requests with more time to settle and brake gave 50 passes on a level plane.')
label(173,'FIGURE 5    /    STRAIGHT DRIVE AT A SHAFT REQUEST OF 2.5 rad/s')
X=lambda s:L+31+315*s/3
Y=lambda v:365-145*v/.40
txt(X(0),196,'Chassis speed (m/s)',9.3,demi,muted)
rect(X(0),Y(.025),315,Y(0)-Y(.025),light)
for v in [0,.1,.2,.3,.4]:
    line(X(0),Y(v),X(3),Y(v))
    txt(X(0)-6,Y(v)+3,f'{v:.1f}',8.6,mono,muted,'r')
for t in [0,.5,1,1.5,2,2.5,3]:
    txt(X(t),382,f'{t:.1f}',8.6,mono,muted,'c')
txt(X(1.5),398,'Elapsed time (s)',9.4,demi,muted,'c')
chart=[]
for file,col,brake,stop in [('bench-early-step.csv',warm,1.05,1.8),('bench-step.csv',teal,1.40,3.0)]:
    trace=rows(file)
    pts=[(float(r['t']),float(r['v'])) for r in trace]
    assert abs(pts[-1][0]-stop)<.001
    # Render every sample in the two archived traces.
    poly([(X(t),Y(v)) for t,v in pts],col,False,1.6)
    peak=min(pts,key=lambda tv:abs(tv[0]-brake))
    dot(X(peak[0]),Y(peak[1]),3,col)
    dot(X(pts[-1][0]),Y(pts[-1][1]),2.5,col)
    chart.append(max(v for t,v in pts if t>stop-.15))
xx=L+367
for y,col,txt0 in [(236,warm,'Initial timing'),(260,teal,'Revised timing')]:
    line(xx,y-3,xx+14,y-3,col,2)
    txt(xx+20,y,txt0,9.8,demi,col)
para(290,'The brake request moved from 1.05 s to 1.40 s. The shaded band marks speeds below 0.025 m/s.',10.1,14.0,xx,R-xx,limit=380)
para(424,'Six wheel disks contact a rigid plane under lunar gravity. The 2 mm initial drop produced a rebound. The first protocol measured it during the preload check. The revised protocol allowed more time for the suspension to settle before applying the same 0.8 s drive pulse.',10.8,15,limit=477)
table(493,[256,118,A-374],['Straight run','Initial','Revised'],[
      ['Mean preload (N)',f"{float(early[0]['preloadN']):.4f}",f"{float(revised[0]['preloadN']):.4f}"],
      ['Time after brake request (s)','0.75','1.60'],
      ['Peak speed in final 0.15 s (m/s)',f'{chart[0]:.6f}',f'{chart[1]:.6f}']],24.0,10.4)
para(617,'Every early run missed the 2.5 N preload tolerance around the 44.064 N static weight. In the revised straight run, braking began at 0.334 m/s and took another 0.1204 m of travel. Five finer solver runs changed braking travel by at most 1.74 micrometres.',10.8,15,limit=674)
note(700,'Revising the timing after the failures changes the test. The results leave the original deadline unmet. These 50 input settings cover a short drive on one surface and provide no lunar navigation success rate. See BENCH5.md for pass criteria.',72)
pdf.showPage()

# 9. Original MATLAB dashboard export and independently logged ROS 2 checks.
page(9,'Mission Control and ROS 2','From obstacle detection to braking',
     'Mission Control replayed the rover braking at 13.65 s on Connecting Ridge. The vehicle then replanned and reached its goal at 112.85 s.')
label(166,'FIGURE 6    /    MATLAB REPLAY    /    WINDOW 13    /    SIX CONTACTS')
screen=ImageReader(str(DOC/'mission-control.png'))
sw,sh=screen.getSize()
height=A*sh/sw
assert height<305
pdf.drawImage(screen,L,H-178-height,width=A,height=height)
para(498,'The orange line marks the planned route. The blue track ends at the rover’s estimated position. The interface test also exercised three cameras, three map layers and timeline seeking, then checked that a refused launch disabled replay.',9.7,13.4,col=muted,limit=531)
head(567,'Two local ROS 2 nodes tested the command deadline')
cold=rows('dds-cold.csv');warm_run=rows('dds.csv')
assert (len(cold),len(warm_run),passed(cold),passed(warm_run))==(30,30,28,30)
def latency(name,data):
    return [name,f'{passed(data)}/{len(data)}',f"{sum(int(r['delivered']) for r in data):,}",
            f"{median(float(r['roundTripMedianMs']) for r in data):.2f}",
            f"{max(float(r['roundTripMaxMs']) for r in data):.2f}"]
table(580,[112,60,91,130,A-393],['DDS run','Passed','Replies','Trial median (ms)','Maximum (ms)'],
      [latency('Cold start',cold),latency('After warm-up',warm_run)],21.8,10.1)
para(667,'Two cold replies exceeded the 250 ms limit. After 40 zero-demand exchanges, all six scenarios passed on five seeds. Timing includes MATLAB dispatch, control and polling. The table gives the median of trial medians. Replaying a command bag matched all 50 payloads.',10.4,14.4,limit=714)
note(726,'The replay above ran offline. The separate DDS trials used one MATLAB process and a reduced rover. Startup delays remain unresolved. ROS5.md records the test boundaries.',52)
pdf.showPage()

# 10. Gridded terrain and closed-loop Multibody runs.
segments=rows('grid.csv')
assert len(segments)==50 and all(int(t['samples'])==181 for t in segments)
nominal=[t for t in segments if not int(t['loss'])]
lost=[t for t in segments if int(t['loss'])]
def count(data,field):
    return sum(int(t[field]) for t in data)
page(10,'Terrain feedback','A command can stop before the rover does',
     f"Across five development slopes, {count(nominal,'passed')}/25 nominal drives and {count(lost,'passed')}/25 command-loss drives met all criteria. Each test covered a one-metre target in a nine-second simulation.")
label(176,'01   /   FIRST NOMINAL PILOT     •     CONNECTING RIDGE 13')
first=rows('network.csv')
x0=L+36; x1=R-9
def graph_x(i):
    return x0+(x1-x0)*i/180
def graph_y(v):
    return 340-135*v/.25
for v in (0,.05,.1,.15,.2,.25):
    y=graph_y(v)
    line(x0,y,x1,y)
    txt(x0-7,y+3,f'{v:.2f}',8.6,mono,muted,'r')
for i in range(10):
    x=graph_x(20*i)
    txt(x,356,str(i),8.8,mono,muted,'c')
for field,col in [('vCmd',warm),('speed',teal)]:
    poly([(graph_x(i),graph_y(float(t[field]))) for i,t in enumerate(first)],col,lw=1.65)
txt(L,196,'m/s',8.6,mono,muted)
txt(R,372,'Simulated seconds',8.6,reg,muted,'r')
for x,col,name in [(L,teal,'Chassis speed'),(L+126,warm,'Forward command')]:
    line(x,376,x+19,376,col,2)
    txt(x+25,379,name,9.5,demi)
para(405,'The first nominal pilot ended 8.71 cm from the target, still moving at 1.12 cm/s. A repeat produced the same motion. In the first loss attempt, the initial exchange took 702 ms. The watchdog had already latched before the planned loss. These pilots are separate from the panel below.',10.6,14.3,limit=453)
label(473,'02   /   FIVE NOISE SEEDS PER SLOPE AND CONDITION')
def grid_row(tile):
    a=[t for t in nominal if int(t['tile'])==tile]
    b=[t for t in lost if int(t['tile'])==tile]
    assert len(a)==len(b)==5
    return [('Shackleton ' if tile==23 else 'Ridge ')+str(tile),
            f"{count(a,'passed')}/5", f"{count(b,'guardOK')}/5", f"{count(b,'passed')}/5",
            f"{100*median(float(t['endSpeed']) for t in b):.2f}"]
table(488,[112,80,90,74,A-356],['Window','Nominal','Loss latch','Loss pass','Final cm/s, loss'],
      [grid_row(i) for i in (7,13,18,20,23)],22,10.1)
para(645,'Loss starts at sample 48. The latch must first engage on sample 52 and keep both commands zero. Both tests require speed below 2.5 cm/s during the last 0.4 s. Nominal runs must finish within 35 cm. Loss runs must finish before x = 2.8 m. Final speeds are medians.',10.4,14.2,limit=696)
note(713,'The 50 runs share five short terrain patches and two local ROS 2 nodes in MATLAB. Contact uses wheel rim points on interpolated terrain. NETWORK5.md explains initialization, timing and the limits of this test.',62)
pdf.showPage()

# 11. Cost-by-speed experiment.
fx=obj('factorial.json')
assert fx['maps']==200 and fx['common_arrivals']==188 and fx['different_paths']==187
page(11,'Paired experiment','What actually costs energy?',
     'Changing both speed and route concealed two effects in the original study. On 200 new synthetic maps, the route changed on 187 of 189 feasible maps. Eleven maps had no route.')
pdf.drawImage(str(DATA/'factorial.png'),L-9,H-405,width=A+18,height=(A+18)*5.6/13)
label(433,'01   /   FOUR CONTROLS ON THE SAME 200 MAPS')
body=[]
for key,name in zip('ABCD',['Distance','Distance + cap','Grade cost','Grade cost + cap']):
    row=[name, str(fx['outcomes'][key]['arrived'])+' / 200']
    for metric,scale,digits in [('Wh',1000,2),('seconds',1,2),('tilt_deg',1,2),('clearance_m',1,3)]:
        row.append(tformat(scale*fx[metric]['means'][key],digits))
    body.append(row)
table(448,[136,70,71,70,69,A-416],['Setting','Arrived','mWh','Time (s)','Tilt (°)','Clearance (m)'],body,22,10)
para(579,'Means use the same 188 complete maps. The other 12 include the 11 refusals and one deadline. On map 15050 the capped grade route stopped 3.77 m short. Peak tilt is the larger absolute pitch or roll. Grade cost cut this by 1.48° on average but reduced estimated clearance by 23 mm.',10.5,14.4,limit=634)
head(664,'Why a lower speed increased consumption')
para(686,'The speed cap extended the mean drive by 10.12 seconds. At the simulated 8 W background load alone, this costs 22.48 mWh, close to the 22.45 mWh total effect. Grade cost saved 5.33 mWh on average. At nominal speed alone its interval includes zero.',10.5,14.4,limit=735)
note(739,'FACTORIAL5.md gives the predeclared design, uncertainty and exclusions. These data come from a simulator with assumed power draw and no dynamic suspension roll.',44)
pdf.showPage()

# 12. Independent wheel-spin and forward model studies.
spin=obj('slipstudy.json')
contact=obj('contactstudy.json')
parity=obj('spin-parity.json')
assert parity['decisions']==2880 and parity['drives']==96 and contact['cases']==50
page(12,'Independent checks','Which assumptions drive the result?',
     'A wheel-spin classifier and a planar braking model both looked stronger after changes to their inputs. Separate comparisons show how much each change contributed.')
label(182,'01   /   FORWARD WHEEL SPIN IN A SIX-CONTACT SIMULATION')
body=[]
for name,split in [('Nominal','nominal'),('Shifted','shifted')]:
    trial=spin[split]['methods']
    follow=spin['followup'][split]['methods']
    body.append([name]+[tformat(group[method]['f1'],3) for group,method in
                        [(trial,'fixed'),(trial,'logistic'),(follow,'fused_spin'),(follow,'logistic')]])
table(201,[102,90,92,118,A-402],['Test setting','Fixed','Logistic','Corrected rule','Logistic repeat'],body,25,10.2)
para(298,'The first pair uses 48 new drives per setting. The last two columns use 48 further drives per setting. All scores are F1. The corrected rule uses the same fix-based drift estimate as the learned classifier. Both thresholds were selected on validation data.',10.7,14.5,limit=349)
para(364,'On those further drives the learned advantage was 0.008 under nominal conditions and 0.021 under stronger slopes, noise and missed fixes. Only the latter paired interval excluded zero. C++ matched every Python decision on all 2,880 primary test windows.',10.7,14.5,limit=422)
label(446,'02   /   ERROR AGAINST 50 LEVEL-PLANE MULTIBODY COMMANDS')
body=[]
for name,profile in [('Nominal contact','nominal'),('Disk friction','friction_only'),('Remove drag','disk_sliding'),
                     ('Disk velocity scale','disk_velocity'),('Add input filter','disk_filter')]:
    errs=contact['profiles'][profile]['errors']
    body.append([name]+[tformat(errs[k]['mae']*1000,2) for k in ['xM','brakingTravelM']]+[tformat(errs['positiveWorkJ']['mae'],3)])
table(462,[169,115,112,A-396],['Cumulative change','Position (mm)','Brake travel (mm)','Work (J)'],body,22,10.3)
para(620,'The largest reduction in mean absolute braking error followed a change to the velocity scale near zero slip. The last configuration underestimated braking travel in 26 cases and overpredicted work in all 50. These are exploratory comparisons against a second model with related assumptions.',10.7,14.6,limit=685)
note(710,'See SLIPSTUDY5.md, SPIN5.md and CONTACTSTUDY5.md. The learned detector runs offline. The rover keeps its original controller and contact model. Neither study measures performance on real soil.',63)
pdf.showPage()

# 13. Scope, reproducibility, provenance and linked primary sources.
page(13,'Scope and references','What the evidence supports',
     'Each experiment tests a different part of the system. Hardware trials, calibrated regolith behaviour and flight qualification remain outside the scope of this report.')
head(180,'Historical baseline and native checks')
para(205,'The v4 archive (V4-RESULTS.md) records 600 arrivals on 100 fresh synthetic maps and 144 regression arrivals. Minimum clearance on the fresh maps was 0.925 m. Those maps were screened for feasibility. The new portable experiment used different maps, vehicle equations and estimation, so the two arrival rates cannot establish a version improvement.',limit=264)
para(289,'The local MATLAB R2026b baseline rerun passed 88 of 88 original checks and the v3 and v4 suites. Simscape, Simscape Multibody and ROS Toolbox were installed and licence-checked. NETWORK5.md gives the contact and transport assumptions. VERIFICATION5.md describes the release checks.',limit=348)
head(380,'Reproduce the core campaigns')
rect(L,397,A,64,deep)
for j,s in enumerate(['python3 tools/nav5.py',
                      'python3 tools/native5.py --source documentation/evidence/v5',
                      'runStudy5(["lunar" "contact" "paired" "faults"])']):
    txt(L+12,414+17*j,s,9.5,mono,mint if j==1 else white)
para(483,'The first command runs the portable study with Python, NumPy and a C++17 compiler. The second reanalyses native logs. Run the last command in MATLAB. A repeat of the portable study reproduced all non-timing fields across 1,350 assignments. All eight navigation tests passed.',10.5,14.5,limit=535)
para(548,'The underlying records are in documentation/evidence/v5. NAV5.md gives the assumptions and commands. Pages 11 and 12 separate speed, route cost and model assumptions. Independent field measurements remain open.',10.5,14.5,limit=589)
head(613,'Scientific sources')
refs=[
    ('NASA Goddard, PGDA product 78. High-resolution LOLA topography for lunar south pole sites.', 'https://pgda.gsfc.nasa.gov/products/78'),
    ('Barker et al. (2021). Improved LOLA elevation maps for south pole landing sites. Planetary and Space Science 203, 105119.', 'https://doi.org/10.1016/j.pss.2020.105119'),
    ('NASA Scientific Visualization Studio. Mons Mouton and the Leibnitz Beta plateau.', 'https://science.nasa.gov/svs/mons-mouton-a-newly-named-lunar-mountain/'),
    ('Koenig, Likhachev and Furcy (2004). Lifelong Planning A*. Artificial Intelligence 155, 93-146.', 'https://doi.org/10.1016/j.artint.2003.12.001'),
    ('Li and Bingham (2022). Terramechanics for LTV Modeling and Simulation. NASA 20220010732.', 'https://ntrs.nasa.gov/citations/20220010732')]
for j,(name,url) in enumerate(refs):
    y=639+j*25
    txt(L,y,f'[{j+1}]',9.6,mono,teal)
    para(y,name,9.7,11.2,L+25,A-25,demi,teal,y+11.3)
    pdf.linkURL(url,(L,H-y-10,R,H-y+10),relative=0,thickness=0)
txt(L,775,'NASA LRO / LOLA supplied the terrain. SELENE is an independent, AI-assisted educational simulation.',9.1,reg,muted)
pdf.showPage()
pdf.save()
