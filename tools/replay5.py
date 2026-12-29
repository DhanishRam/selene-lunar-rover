"""Generate a single offline HTML file from an actual simulated traverse."""
import csv
import json
import math
from pathlib import Path
from lunar import terrain, support

ROOT=Path(__file__).resolve().parents[1]
DATA=ROOT/'documentation/evidence/v5'


def payload():
    with (DATA/'ros-drive.csv').open() as stream:
        rows=list(csv.DictReader(stream))
    with (DATA/'ros-route.csv').open() as stream:
        route=[[int(r['x']),int(r['y'])] for r in csv.DictReader(stream)]
    assert route[0]==[2,12] and route[-1]==[10,15]
    assert len(rows)==821 and all(abs(float(r['t'])-(i+1)*.05)<1e-7 for i,r in enumerate(rows))
    assert all(r['guard'] in {'command','slip','ready'} for r in rows)
    assert rows[-1]['parked']=='1' and float(rows[-1]['speed'])==0
    assert math.hypot(float(rows[-1]['x'])-10,float(rows[-1]['y'])-15)<.35
    assert all(r['est_x'] for r in rows[9:])
    keys='t x y z roll pitch yaw speed yaw_rate wh power margin rocker_l rocker_r bogie_l bogie_r path parked sensor_ax sensor_gyro est_x est_y est_yaw cmd_v cmd_w slip_alert'.split()
    wheels=['lf','lm','lr','rf','rm','rr']
    keys += [field+'_'+k for field in ['omega','theta','steer','height','normal'] for k in wheels]
    series={name:[float(r[name]) if r[name] else None for r in rows] for name in keys}
    series['guard']=[r['guard'] for r in rows]
    series['rays']=[[float(r[f'scan_{i:02d}']) for i in range(31)] for r in rows]
    assert all(.04<=v<=4. for scan in series['rays'] for v in scan)
    m=terrain('Site01',13)
    assert (support('Site01',13)['count']>0).sum()==17
    assert not m['missing'].any() and not any(m['blocked'][y,x] for x,y in route)
    data=dict(z=m['z'].round(6).tolist(),slope=m['slopeDeg'].round(4).tolist(),
              series=series,route=route,source=m['source'])
    return json.dumps(data,separators=(',',':'),allow_nan=False).replace('<','\\u003c')


HTML=r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="color-scheme" content="dark">
<title>SELENE 5 · South pole traverse</title>
<style>
*{box-sizing:border-box}
:root{--base:#08131e;--panel:#0e1e2d;--line:#2a4052;--dim:#adc1cf;--text:#edf5f9;--teal:#63e5d6;--gold:#ffca73;--mono:"SFMono-Regular",Menlo,Consolas,monospace}
body{background:var(--base);color:var(--text);font:15px/1.42 "Avenir Next",system-ui,sans-serif;margin:0}
main,header,footer{max-width:1590px;margin:0 auto;padding:0 clamp(14px,3vw,56px)}
header,footer,.row,.tools,.choices,.legend,.transport,.scale,.readout,.stat,.wheel{display:flex;align-items:center}
header{min-height:78px;gap:16px}
header strong{display:flex;align-items:center;gap:11px;font-size:20px;letter-spacing:.06em}
header svg{width:40px;height:40px}
h1,h2,p{margin:0}
h1{font-size:17px;font-weight:500;color:#d3e1e9;padding-left:18px;border-left:1px solid var(--line)}
h2{font-size:16px;font-weight:650}
button,select,input{font:inherit;color:inherit;cursor:pointer}
button,select{background:#14293b;border:1px solid #355066;border-radius:6px;padding:7px 12px;font-size:13px;line-height:1.35}
button:disabled{cursor:default;opacity:.4}
button:enabled:hover,select:hover{background:#244159;color:white}
button:focus-visible,input:focus-visible,select:focus-visible{outline:3px solid var(--teal);outline-offset:3px}
button[aria-pressed=true]{background:#254d59;color:#a1fff1;border-color:#4c949b}
header button{margin-left:auto}
.tag{font-size:13px;color:var(--dim);display:flex;gap:7px;align-items:center}
.tag:before{content:"";border:1.5px solid #8eaac0;width:7px;height:7px;border-radius:50%}
.layout{display:grid;grid-template-columns:minmax(0,1fr) clamp(315px,26vw,410px);border:1px solid var(--line);border-radius:12px;overflow:hidden;background:var(--panel)}
.deck{display:flex;flex-direction:column;min-width:0}
.tools{min-height:58px;justify-content:space-between;gap:12px;padding:10px 16px;border-bottom:1px solid var(--line)}
.choices{gap:5px}
.choices button{background:transparent;border:1px solid transparent;color:var(--dim)}
.choices button:hover{background:#243e51;color:white}
.choices button[aria-pressed=true]{background:#254552;color:#aefff5;border-color:#43747c}
label{font-size:13px;display:flex;align-items:center;gap:7px;color:#d8e9f4}
input[type=checkbox]{width:16px;height:16px;accent-color:var(--teal)}
.viewport{min-height:345px;position:relative;flex:auto;overflow:hidden;background:#091622}
canvas{display:block;width:100%;height:100%}
#stage{position:absolute;inset:0;touch-action:pan-y}
.over{position:absolute;pointer-events:none;left:18px;right:18px;display:flex;align-items:center;justify-content:space-between;gap:10px}
.top{top:16px}.bottom{bottom:15px}
.note,.mode{border-radius:5px;padding:7px 10px;background:rgba(6,19,30,.87);font-size:12px}
.note{font-family:var(--mono);color:#d0e1ec}
.mode{color:var(--teal);font-weight:600}
.mode.caution{color:var(--gold)}
.legend{gap:18px;flex-wrap:wrap;padding:11px 18px;font-size:12px;color:#d5e4ea;border-block:1px solid var(--line)}
.legend span{display:flex;align-items:center;gap:7px}
.legend i{display:block;width:19px;height:0;border-bottom:3px solid}
.legend span:first-child i{border-color:var(--gold);border-bottom-style:dashed}
.legend span:nth-child(2) i{border-color:#fff}
.legend span:nth-child(3) i{border-color:var(--teal)}
.legend span:last-child i{border-color:#7bafee}
aside{border-left:1px solid var(--line);display:flex;flex-direction:column}
aside section{padding:14px 18px;flex:1}
aside section+section{border-top:1px solid var(--line)}
.row,.readout,.wheel,.scale,footer{justify-content:space-between;gap:10px}
small,.dim,footer{font-size:12px;color:var(--dim)}
.mapbox{height:clamp(148px,19.5vh,224px);margin:10px 0 6px;border-radius:5px;overflow:hidden;background:#091826}
.readout{font-size:13px;color:var(--dim);margin-top:5px}
b,output,.num{font:500 13px/1.45 var(--mono);font-variant-numeric:tabular-nums;color:var(--text)}
.stats{display:grid;grid-template-columns:repeat(4,1fr);padding:13px 12px;gap:8px;border-bottom:1px solid var(--line)}
.stat{align-items:flex-start;flex-direction:column;padding-left:8px;gap:3px}
.stat+.stat{border-left:1px solid var(--line);padding-left:16px}
.stat span{font-size:12px;color:var(--dim)}
.stat output{font-size:clamp(15px,1.45vw,21px)}
.transport{padding:14px 18px 8px;gap:8px}
.transport button{min-width:36px;height:36px;display:flex;align-items:center;justify-content:center;padding:7px}
.transport select{height:36px;padding:6px}
button#play{background:var(--teal);color:#072126;border:none;min-width:73px;gap:6px;font-weight:650}
button#play:hover{background:#9bfff1}
#time{font-size:14px;margin-left:5px}
.transport select{margin-left:auto}
.timeline{height:53px;position:relative;margin:0 19px}
.timeline input{position:absolute;inset:0;width:100%;height:100%;opacity:0;margin:0}
.timeline:focus-within{outline:2px solid var(--teal);outline-offset:2px}
.events{padding:6px 18px 14px;display:flex;gap:6px;flex-wrap:wrap}
.events button{padding:5px 9px;color:#cee2ec;font-size:12px}
.events button:hover{color:white}
.events span{font:11px var(--mono);color:var(--gold);margin-right:6px}
.wheel{font-size:12px;color:var(--dim);margin-top:9px}
.wheel>span{width:48px;text-align:center}
.spin{flex:1;height:6px;position:relative;background:#304659;border-radius:2px;overflow:hidden}
.spin i{display:block;position:absolute;background:var(--teal);height:100%;right:0}
.spin:last-of-type i{left:0;right:auto}
.wheel b{min-width:49px;text-align:right;font-size:12px}
.wheel b:first-child{text-align:left}
.wheel-labels{margin:11px 0 0}
.range{height:4px;background:#32485b;border-radius:4px;margin-top:7px}
.range i{background:var(--teal);width:0;display:block;height:100%;border-radius:4px}
footer{padding-top:13px;padding-bottom:20px;align-items:flex-start}
footer span:last-child{text-align:right}
dialog{background:#112738;color:var(--text);max-width:min(590px,94vw);padding:24px;border:1px solid #456477;border-radius:12px}
dialog::backdrop{background:#03101dde}
dialog p{margin-top:13px;color:#d6e6ef;font-size:14px}
dialog a{color:var(--teal)}
noscript{padding:22px;display:block;color:var(--gold)}
@media(max-width:1050px){
header{gap:12px}.tag{display:none}.stat+.stat{padding-left:8px}
.tools{padding:9px 12px;gap:8px}.choices button{padding:6px 8px}
.legend{gap:12px}.transport{padding-inline:12px}.transport button{min-width:32px}
}
@media(min-width:891px) and (max-height:820px){
header{min-height:60px}.tools{min-height:48px;padding-block:6px}
aside section{padding-block:9px}.mapbox{height:138px}
.viewport{min-height:300px}.legend{padding-block:8px}
.stats{padding-block:9px}.readout{margin-top:3px}.wheel{margin-top:6px}
.transport{padding-block:10px 6px}.events{padding-block:5px 10px}
footer{padding-top:9px}
}
@media(max-width:890px){
.layout{grid-template-columns:1fr}aside{border-left:none;border-top:1px solid var(--line);display:grid;grid-template-columns:1fr 1fr}
aside section+section{border:0;border-left:1px solid var(--line)}
aside section:last-child{grid-column:1/-1;border:0;border-top:1px solid var(--line)}
.viewport{min-height:clamp(310px,55vw,470px)}
header{min-height:65px}
}
@media(max-width:580px){
header strong{font-size:15px;gap:5px}header svg{width:30px}
header{gap:9px;flex-wrap:wrap;padding-block:9px}
h1{order:3;width:100%;border:0;padding:0;font-size:14px}
button,select{padding:6px 8px}.tools{flex-wrap:wrap;gap:5px}
.choices{width:100%;justify-content:space-between}.choices button{flex:1}
.stats{grid-template-columns:1fr 1fr;padding:10px;gap:10px}
.stat:nth-child(3){border:none}
.transport{flex-wrap:wrap;gap:5px}.transport select{height:33px;max-width:71px}
#time{font-size:12px;margin-left:0}.transport small{display:none}
.legend{gap:6px 13px;padding:9px 12px}.legend span{font-size:11px;gap:5px}
.legend i{width:13px}.note,.mode{font-size:11px;padding:6px 7px}
.over{left:10px;right:10px}.bottom .note:last-child{display:none}
aside{display:flex}aside section+section{border-left:0;border-top:1px solid var(--line)}
.mapbox{height:205px}footer{flex-direction:column}footer span:last-child{text-align:left}
}
</style>
</head>
<body>
<header>
<strong><svg viewBox="0 0 42 42" aria-hidden="true"><circle cx="21" cy="21" r="14" fill="#dae6ee"/><path d="M28 8Q15 20 29 33A14 14 0 0 0 28 8" fill="#82a1b5"/><ellipse cx="21" cy="21" rx="21" ry="7" stroke="#63e5d6" stroke-width="1.6" fill="none" transform="rotate(-34 21 21)"/><circle cx="36.1" cy="8" r="2.3" fill="#ffca73"/></svg>SELENE 5</strong>
<h1>South pole traverse</h1>
<button id="about">About this run</button><span class="tag">Recorded simulation</span>
</header>
<main>
<noscript>JavaScript is required for this offline replay.</noscript>
<div class="layout">
<section class="deck" aria-label="Interactive drive replay">
<div class="tools">
<div class="choices" aria-label="Camera">
<button id="chase" aria-pressed="true">Chase</button>
<button id="orbit" aria-pressed="false">Side view</button>
<button id="map" aria-pressed="false">Overhead</button>
</div>
<label><input type="checkbox" id="scan" checked>Scan fan</label>
<select id="layer" aria-label="Terrain layer"><option value="height">Elevation</option><option value="slope">Slope</option></select>
</div>
<div class="viewport">
<canvas id="stage" aria-label="Articulated rover on a shaded digital elevation model with simulated range beams" role="img"></canvas>
<div class="over top"><span id="mode" class="mode"></span><span id="bearing" class="note"></span></div>
<div class="over bottom"><span id="sample" class="note"></span><span id="surfaceKey" class="note"></span></div>
</div>
<div class="legend"><span><i></i>Plan</span><span><i></i>Simulated path</span><span><i></i>Estimate</span><span><i></i>Scan</span></div>
<div class="stats">
<div class="stat"><span>Speed</span><output id="speed"></output></div>
<div class="stat"><span>Distance driven</span><output id="distance"></output></div>
<div class="stat"><span>Energy used</span><output id="used"></output></div>
<div class="stat"><span>Support margin</span><output id="margin"></output></div>
</div>
<div class="transport">
<button id="home" title="Restart (Home)" aria-label="Restart"><svg width="17" height="17" viewBox="0 0 20 20" fill="none" stroke="currentColor" stroke-width="2"><path d="M3 9a7 7 0 1 1 2 6 M2 3v7h7"/></svg></button>
<button id="prev" title="One sample back (←)" aria-label="Previous sample">◀</button>
<button id="play" aria-label="Play recording"></button>
<button id="next" title="One sample forward (→)" aria-label="Next sample">▶</button>
<output id="time"></output><small>/ 41.05 s</small>
<select id="rate" aria-label="Playback speed"><option value=".25">0.25×</option><option value=".5">0.5×</option><option value="1" selected>1×</option><option value="2">2×</option><option value="4">4×</option></select>
</div>
<div class="timeline" title="Speed in m/s. Amber marks slip alerts."><canvas id="chart" aria-hidden="true"></canvas>
<input id="seek" type="range" min="0" max="820" value="0" step="1" aria-label="Seek through the speed trace"></div>
<div class="events" id="events" aria-label="Recorded events"></div>
</section>
<aside aria-label="Telemetry">
<section>
<div class="row"><h2>Navigation</h2><small>Site 01 · Window 13</small></div>
<div class="mapbox"><canvas id="mini" aria-label="Grid-aligned detail of the route, goal and estimated position" role="img"></canvas></div>
<div class="readout">True position <output id="trueXY"></output></div>
<div class="readout">Estimated position <output id="estXY"></output></div>
<div class="readout">Position error <output id="error"></output></div>
</section>
<section>
<div class="row"><h2>Body and sensors</h2><small>20 Hz</small></div>
<div class="readout">Pitch / roll <output id="attitude"></output></div>
<div class="readout">Gyro yaw rate <output id="gyro"></output></div>
<div class="readout">Longitudinal IMU <output id="accel"></output></div>
<div class="readout">Nearest range <output id="range"></output></div>
<div class="readout">Battery / draw <output id="battery"></output></div>
<div class="range"><i id="bar"></i></div>
</section>
<section>
<div class="row"><h2>Wheel speeds</h2><small>rad/s</small></div>
<div class="row wheel-labels"><small>Left</small><small>Right</small></div>
<div id="wheels"></div>
<div class="readout">Rockers L / R <output id="rockers"></output></div>
<div class="readout">Bogies L / R <output id="bogies"></output></div>
</section>
</aside>
</div>
</main>
<footer><span>NASA GSFC · LRO LOLA · 5 m elevation grid, interpolated to 1 m</span><span>Offline model · Simulated sensors and wheel contact</span></footer>
<dialog id="info">
<div class="row"><h2>What this recording shows</h2><button id="close">Close</button></div>
<p>The rover follows an 11 m planned route on a south polar terrain patch. Its simulated sensors guide a local position estimate and a controller. Amber bars under the speed trace mark the intervals when the slip detector limits speed.</p>
<p>The terrain comes from <a href="https://pgda.gsfc.nasa.gov/products/78" target="_blank" rel="noopener noreferrer">NASA GSFC LRO LOLA Site 01</a>, window 13. The patch centre is 89.4632° S, 137.5020° W. The elevation model has 5 m spacing. Only 17 of 143 cells in the buffered native patch hold a laser return. Interpolation adds no measured detail. Shading, contours and rover materials are display aids.</p>
<p>The six-wheel numerical model uses simplified contact forces. Its 31 simulated beams cover 180° out to 4 m and intersect map exclusion cells. Coordinates use the projected polar grid. The map arrow indicates increasing grid Y, which differs from geographic north. Yaw is measured counterclockwise from +x.</p>
<p>Seed 5100 was recorded with the controller and physical model in one process. The file contains no live ROS traffic, Simscape run or hardware data. The support margin is the modelled distance from the centre of pressure to the support rectangle edge.</p>
<p>Press Space to play or pause, the arrow keys to move one sample, and Home or End to jump. The four event buttons select recorded moments. All playback works offline.</p>
</dialog>
<script>
'use strict';
const D=__PAYLOAD__;
const $=id=>document.getElementById(id), S=D.series, N=S.t.length;
const {cos,sin,PI,abs,min,max,round,hypot,floor,sqrt}=Math;
const clamp=(a,l,h)=>max(l,min(h,a)), deg=a=>a*180/PI;
const teal='#63e5d6',amber='#ffca73',white='#f5f8fb',blue='#8cc7ff';
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const add=(a,b,k=1)=>[a[0]+k*b[0],a[1]+k*b[1],a[2]+k*b[2]];
const sub=(a,b)=>add(a,b,-1), unit=a=>a.map(v=>v/hypot(...a));
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
let frame=0, camera='chase', running=false, reference=0, start=0, timer=0;
const axes=['lf','lm','lr','rf','rm','rr'];
function canvas(id){
  const c=$(id), rect=c.getBoundingClientRect(), w=max(1,round(rect.width)),h=max(1,round(rect.height));
  const ratio=clamp(window.devicePixelRatio||1,1,2),ctx=c.getContext('2d');
  if(c.width!==round(w*ratio)||c.height!==round(h*ratio)){
    c.width=round(w*ratio);c.height=round(h*ratio);
  }
  ctx.setTransform(ratio,0,0,ratio,0,0);ctx.clearRect(0,0,w,h);
  ctx.lineCap='round';ctx.lineJoin='round';return [ctx,w,h];
}
function trace(c,points,fill=null,stroke=null,width=1,dash=[]){
  if(points.length<2)return;
  c.beginPath();c.moveTo(points[0][0],points[0][1]);
  for(let i=1;i<points.length;i++)c.lineTo(points[i][0],points[i][1]);
  if(fill){c.closePath();c.fillStyle=fill;c.fill()}
  if(stroke){c.setLineDash(dash);c.strokeStyle=stroke;c.lineWidth=width;c.stroke();c.setLineDash([])}
}
function circle(c,p,r,fill,stroke=null,width=1){
  c.beginPath();c.arc(p[0],p[1],r,0,2*PI);
  if(fill){c.fillStyle=fill;c.fill()}
  if(stroke){c.strokeStyle=stroke;c.lineWidth=width;c.stroke()}
}
function ground(x,y,offset=0){
  const i=clamp(floor(x),0,35),j=clamp(floor(y),0,23),u=x-i,v=y-j;
  const a=D.z[j],b=D.z[j+1];
  return [x,y,(1-v)*(a[i]*(1-u)+a[i+1]*u)+v*(b[i]*(1-u)+b[i+1]*u)+offset];
}
const zMin=min(...D.z.flat()), zMax=max(...D.z.flat());
const surface=[], isolines=[];
for(let y=0;y<24;y++)for(let x=0;x<36;x++){
  const corners=[ground(x,y),ground(x+1,y),ground(x+1,y+1),ground(x,y+1)];
  const z=corners.map(v=>v[2]);
  const rel=(z.reduce((a,b)=>a+b)/4-zMin)/(zMax-zMin);
  const slope=D.slope[y][x]/12;
  const shade=(z[1]-z[3])*1.55;
  const lit=clamp(rel+shade,0,1);
  const rgb=(a,b,t)=>'rgb('+a.map((v,i)=>round(v+t*(b[i]-v))).join(',')+')';
  surface.push({corners,elevation:rgb([21,43,66],[84,108,126],lit),
    slope:rgb([28,69,91],[173,110,58],clamp((slope-.16)*1.35,0,1))});
  for(let v=Math.ceil(min(...z)*10);v<=floor(max(...z)*10);v++){
    const hits=[];
    for(let k=0;k<4;k++){
      const m=(k+1)%4,h=v/10;
      if((z[k]<h)!==(z[m]<h))hits.push(add(corners[k],sub(corners[m],corners[k]),(h-z[k])/(z[m]-z[k])));
    }
    while(hits.length>=2)isolines.push([hits.pop(),hits.pop(),v%5===0]);
  }
}
function heading(i=frame){return S.yaw[i]}
function projector(w,h,mini){
  if(mini||camera==='map'){
    const scale=max(.1,mini?min((w-24)/13.4,(h-20)/7.1):min((w-46)/15.5,(h-92)/12.8));
    return {flat:true,scale,view:[0,0,-1],project:([x,y,z])=>[w/2+(x-(mini?6.4:7.35))*scale,h/2-(y-(mini?13.25:13.6))*scale,2000-z]};
  }
  const chase=camera==='chase',a=heading()+(chase?.84:1.89);
  const tilt=chase?.51:.31,r=chase?2.35:1.92;
  const focus=[S.x[frame],S.y[frame],S.z[frame]];
  const right=[sin(a),-cos(a),0],down=[-cos(a)*sin(tilt),-sin(a)*sin(tilt),-cos(tilt)];
  const view=[cos(a)*cos(tilt),sin(a)*cos(tilt),-sin(tilt)];
  const f=max(1,min(h*1.08,w*.94)),center=chase?.41:.48;
  return {flat:false,view,scale:f/r,project:p=>{
    const q=sub(p,focus),d=dot(q,view)+r;
    const ratio=f/max(.05,d);
    return [center*w+dot(q,right)*ratio,h*.565+dot(q,down)*ratio,d];
  }};
}
function visible(P,w,h){
  return !P.every(v=>v[2]<.14)&&!P.every(v=>v[0]<-4)&&!P.every(v=>v[0]>w+4)
      && !P.every(v=>v[1]<-4)&&!P.every(v=>v[1]>h+4);
}
function drawTerrain(c,w,h,lens,mini){
  const P=lens.project,layer=$('layer').value;
  const sky=c.createLinearGradient(0,0,0,h);
  sky.addColorStop(0,'#071420');sky.addColorStop(1,'#12273c');c.fillStyle=sky;c.fillRect(0,0,w,h);
  for(const tile of surface){
    const p=tile.corners.map(P);
    if(!visible(p,w,h))continue;
    const fill=layer==='slope'?tile.slope:tile.elevation;
    trace(c,p,fill,fill,1.35);
    trace(c,p,null,'rgba(185,222,241,.20)',mini?.5:.8);
  }
  for(const [p,q,major] of isolines){
    const seg=[P(p),P(q)];
    if(visible(seg,w,h))trace(c,seg,null,major?'#bad4df66':'#c1d7e33a',major?1:.55);
  }
  if(!lens.flat){
    const fog=c.createLinearGradient(0,0,0,h*.40);
    fog.addColorStop(0,'#071523ef');fog.addColorStop(.46,'#0a192b6b');fog.addColorStop(1,'#0a192b00');
    c.fillStyle=fog;c.fillRect(0,0,w,h*.40);
  }
  if(lens.flat){
    const p=P(ground(1,13)),q=P(ground(2,13));
    const gap=q[0]-p[0],y=h-(mini?15:62);
    trace(c,[[14,y-4],[14,y],[14+gap,y],[14+gap,y-4]],null,white,1.4);
    c.font='11px Menlo, monospace';c.fillStyle=white;c.textAlign='left';c.fillText('1 m',19+gap,y+2);
    const a=w-19,b=mini?17:65;
    trace(c,[[a,b],[a-4,b+13],[a,b+10],[a+4,b+13]],white);
    c.textAlign='center';c.fillText('+Y',a,b-3);
  }
}
const route=D.route.map(([x,y])=>ground(x,y,.007));
const truth=S.x.map((x,i)=>ground(x,S.y[i],.012));
const estimates=S.est_x.map((x,i)=>x===null?null:ground(x,S.est_y[i],.014));
function drawRoute(c,w,h,lens,mini){
  const P=lens.project,i=frame,x=S.x[i],y=S.y[i],a=heading();
  if($('scan').checked){
    const fx=x+.18*cos(a),fy=y+.18*sin(a),o=P(ground(fx,fy,.02));
    const rays=S.rays[i].map((r,j)=>{const t=a+(j-15)*PI/30;return P(ground(fx+r*cos(t),fy+r*sin(t),.02))});
    // A clipped fan avoids drawing across the view when a beam falls behind the camera.
    for(let j=0;j<rays.length-1;j++){
      if(rays[j][2]>.12&&rays[j+1][2]>.12)
        trace(c,[o,rays[j],rays[j+1]],'#61acff20','#a0d8ff17',.7);
    }
    rays.forEach((p,j)=>{
      if(p[2]<=.12)return;
      if(j%3===0)trace(c,[o,p],null,'#98cfff65',mini?.6:1);
      circle(c,p,mini?1.2:2.1,blue);
      if(j&&rays[j-1][2]>.12)trace(c,[rays[j-1],p],null,'#84c5ffac',1);
    });
  }
  function path(points,color,width,dash=[]){
    let part=[];
    for(const v of points){
      const p=v&&P(v);
      if(p&&p[2]>.12){part.push(p);continue}
      trace(c,part,null,color,width,dash);part=[];
    }
    trace(c,part,null,color,width,dash);
  }
  path(route,'#142435b0',mini?3.5:5.5);
  path(route,amber,mini?1.9:3,[7,6]);
  const t=truth.slice(0,i+1),e=estimates.slice(0,i+1);
  path(t,'#142539b8',mini?4:7);path(t,white,mini?2.4:4.3);
  path(e,teal,mini?1.6:2.4,[3,3]);
  for(const k of [0,route.length-1]){
    const p=P(route[k]);
    if(p[2]<.2)continue;
    circle(c,p,mini?4:6,'#1b364a',amber,1.8);
    if(lens.flat){
      c.font='600 11px system-ui';c.textAlign='left';
      c.lineWidth=3;c.strokeStyle='#112232';
      const txt=k?'Goal':'Start';
      const u=p[0]+(mini?12:12+lens.scale*.52), v=p[1]+(k?-9:17);
      c.strokeText(txt,u,v);c.fillStyle=white;c.fillText(txt,u,v);
    }
  }
  if(estimates[i]){
    const p=P(estimates[i]);
    circle(c,p,mini?5:7,null,teal,1.8);
  }
  if(mini){
    const v=P(truth[i]),point=(f,l)=>[v[0]+f*cos(a)-l*sin(a),v[1]-f*sin(a)-l*cos(a)];
    trace(c,[point(10,0),point(-7,6),point(-4,0),point(-7,-6)],white,'#113648',1.6);
  }
}
function drawRover(c,lens){
  const i=frame,a=heading(),pitch=S.pitch[i],roll=S.roll[i];
  const B=[S.x[i],S.y[i],S.z[i]],P=lens.project,scale=lens.scale;
  const F=[cos(a)*cos(pitch),sin(a)*cos(pitch),sin(pitch)];
  const Y0=[-sin(a),cos(a),0],Z0=cross(F,Y0);
  const L=add(Y0.map(q=>q*cos(roll)),Z0,sin(roll)),U=cross(F,L);
  const body=(x,y,z)=>add(add(add(B,F,x),L,y),U,z);
  const sun=unit([-.3,-.62,.9]), tire=[33,43,52],steel=[174,196,208],brass=[240,160,55],dark=[49,67,83];
  const wheel=axes.map((key,j)=>{
    const x=[.4,0,-.4][j%3],y=j<3?.29:-.29;
    return [B[0]+x*cos(a)-y*sin(a),B[1]+x*sin(a)+y*cos(a),S['height_'+key][i]+.14];
  });
  function castShadow(center,rx,ry,opacity){
    const polygon=Array.from({length:26},(_,k)=>{
      const t=2*PI*k/26,x=rx*cos(t),y=ry*sin(t);
      return P(ground(center[0]+x*cos(a)-y*sin(a),center[1]+x*sin(a)+y*cos(a),.005));
    });
    trace(c,polygon,'rgba(3,11,18,'+opacity+')');
  }
  castShadow(add(B,[.06,.13,0]),.67,.37,.30);castShadow(B,.57,.31,.34);
  wheel.forEach(p=>castShadow(p,.14,.061,.57));
  let faces=[];
  function face(mesh,color,shade=true,outline=.5){
    const normal=unit(cross(sub(mesh[1],mesh[0]),sub(mesh[2],mesh[0])));
    const strength=shade?.57+.40*max(0,dot(normal,sun))+.18*max(0,-dot(normal,lens.view)):1;
    const fill='rgb('+color.map(v=>clamp(round(v*strength),0,255)).join(',')+')';
    const points=mesh.map(P);
    const d=points.reduce((sum,p)=>sum+p[2],0)/points.length;
    faces.push({points,d,fill,outline});
  }
  function paint(){
    faces.sort((a,b)=>b.d-a.d);
    for(const f of faces)trace(c,f.points,f.fill,f.outline?'#0c1827a0':f.fill,f.outline||.65);
    faces=[];
  }
  function box(center,X,Y,Z,x,y,z,color){
    const v=[];
    for(let j=0;j<8;j++)v.push(add(add(add(center,X,(j&1?x:-x)/2),Y,(j&2?y:-y)/2),Z,(j&4?z:-z)/2));
    for(const f of [[0,2,3,1],[0,1,5,4],[2,6,7,3],[0,4,6,2],[1,3,7,5],[4,5,7,6]])
      face(f.map(k=>v[k]),color);
  }
  function bar(a,b,width,color){
    const v=sub(b,a),u=unit(v),n=unit(cross(u,U));
    box(add(a,v,.5),u,n,cross(u,n),hypot(...v),width,width,color);
  }
  function drum(center,H,V,A,radius,width,colors,angle=0,count=24){
    const ring=offset=>Array.from({length:count},(_,j)=>{
      const t=angle+j*2*PI/count;
      return add(add(add(center,H,radius*cos(t)),V,radius*sin(t)),A,offset);
    });
    const b=ring(-width/2),t=ring(width/2);
    for(let j=0;j<count;j++){
      const k=(j+1)%count;
      face([b[j],b[k],t[k],t[j]],colors[j%colors.length],true,colors.length>1?.45:0);
    }
    face(t,colors[0]);face(b.reverse(),colors[0]);
  }
  function wheels(start){
    for(let j=start;j<start+3;j++){
      const p=wheel[j],key=axes[j],steer=S['steer_'+key][i],theta=S['theta_'+key][i];
      const H=add(F.map(v=>v*cos(steer)),L,sin(steer));
      const A=add(L.map(v=>v*cos(steer)),F,-sin(steer));
      const down=U.map(v=>-v);
      drum(p,H,down,A,.14,.09,[tire,[84,99,109]],theta,28);
      paint();
      if(lens.flat)continue;
      const out=dot(A,lens.view)<0?1:-1;
      const hub=add(p,A,out*.049);
      const rim=(t,r)=>P(add(add(hub,H,cos(t)*r),down,sin(t)*r));
      function ring(r,fill,stroke,width=.8){
        const points=Array.from({length:26},(_,k)=>rim(k*2*PI/26,r));
        trace(c,points,fill,stroke,width);
      }
      ring(.133,'#192530','#5b7181');ring(.104,'#697f8f','#bac9d2');
      ring(.087,'#192d3f','#394e60');
      for(let k=0;k<6;k++){
        const t=theta+k*PI/3;
        trace(c,[rim(t,.022),rim(t,.083)],null,'#afbec8',max(1,scale*.013));
        circle(c,rim(t,.097),max(.65,scale*.0045),'#233447');
      }
      ring(.046,'#35495c','#7d919e');ring(.031,'#f4b454','#ffe0a3');
      trace(c,[rim(theta,.033),rim(theta,.093)],null,'#ffbd5d',max(1.2,scale*.008));
    }
  }
  function linkage(side,start){
    const rocker=S[side>0?'rocker_l':'rocker_r'][i],bogie=S[side>0?'bogie_l':'bogie_r'][i];
    const pivot=body(0,side*.238,0);
    const local=(p,x,z,r)=>add(add(p,F,x*cos(r)-z*sin(r)),U,z*cos(r)+x*sin(r));
    const bog=local(pivot,-.2,-.1,rocker);
    const end=[local(pivot,.4,-.20,rocker),local(bog,.2,-.1,rocker+bogie),local(bog,-.2,-.1,rocker+bogie)];
    bar(pivot,bog,.038,brass);bar(pivot,end[0],.041,brass);
    bar(bog,end[1],.035,steel);bar(bog,end[2],.035,steel);
    for(let k=0;k<3;k++)bar(end[k],wheel[start+k],.035,dark);
    for(const p of [pivot,bog])drum(p,F,U.map(v=>-v),L,.041,.06,[dark],0,12);
    paint();
    for(const p of [pivot,bog])circle(c,P(p),max(.95,scale*.019),'#ffc96c','#27394a');
  }
  wheels(0);linkage(1,0);
  box(B,F,L,U,.60,.42,.20,[190,202,211]);paint();
  box(body(0,0,.104),F,L,U,.595,.416,.018,[214,221,222]);
  box(body(-.06,0,.121),F,L,U,.408,.362,.024,dark);paint();
  for(let j=0;j<8;j++){
    const x=-.241+j*.052;
    box(body(x,0,.136),F,L,U,.041,.338,.012,[69,92,114]);
  }
  paint();
  // Small IMU housing and scanner mount follow the chassis frame.
  box(body(0,0,.155),F,L,U,.091,.074,.038,steel);
  box(body(.18,0,.14),F,L,U,.06,.06,.08,dark);
  drum(body(.18,0,.182),F,L,U,.056,.058,[brass],0,16);
  paint();
  drum(body(.18,0,.185),F,L,U,.057,.023,[dark],0,16);
  paint();
  if(dot(F,lens.view)>0)for(const s of [-1,1]){
    const left=body(-.301,s*.14,.024),right=body(-.301,s*.064,.024);
    trace(c,[P(left),P(right)],null,'#33495a',max(1.8,scale*.038));
    trace(c,[P(left),P(right)],null,s<0?teal:amber,max(1,scale*.014));
  }
  linkage(-1,3);wheels(3);
}
function scene(id,mini=false){
  const [c,w,h]=canvas(id),lens=projector(w,h,mini);
  drawTerrain(c,w,h,lens,mini);
  drawRoute(c,w,h,lens,mini);
  if(!mini)drawRover(c,lens);
}
function timeline(){
  const [c,w,h]=canvas('chart');
  const x=i=>2+(w-4)*i/(N-1), y=v=>h-11-v*(h-17)/.44;
  for(let i=0;i<N;i++){
    if(S.slip_alert[i]){
      c.fillStyle='#ffca73';c.fillRect(x(i),h-7,(w-4)/(N-1)+.4,3);
    }
  }
  const line=S.speed.map((v,i)=>[x(i),y(v)]);
  trace(c,[[2,h-11],...line,[w-2,h-11]],'#194152');
  trace(c,line,null,'#66ccce',1.4);
  trace(c,[[x(frame),1],[x(frame),h-2]],null,white,1.6);
  circle(c,line[frame],4,teal,'#0a2638',1.4);
}
const number=(v,n=2)=>Math.abs(v)<.5*10**(-n)?(0).toFixed(n):v.toFixed(n);
const xy=(x,y)=>number(x)+', '+number(y)+' m';
const results={};
function wheelRow(name,a,b){
  const row=document.createElement('div');row.className='wheel';
  function bar(key,reverse){
    const label=document.createElement('b'),base=document.createElement('div'),fill=document.createElement('i');
    base.className='spin';base.append(fill);
    if(reverse)row.append(base,label);else row.append(label,base);
    results[key]={label,fill};
  }
  bar(a,false);
  const mid=document.createElement('span');mid.textContent=name;row.append(mid);
  bar(b,true);
  $('wheels').append(row);
}
wheelRow('Front','lf','rf');wheelRow('Middle','lm','rm');wheelRow('Rear','lr','rr');
function put(id,value){$(id).textContent=value}
function draw(){
  const i=frame, t=S.t[i], x=S.x[i],y=S.y[i],ex=S.est_x[i],ey=S.est_y[i];
  const protectedSpeed=S.guard[i]==='slip',moving=abs(S.yaw_rate[i])>.15;
  const mode=ex===null?'Waiting for fix':i===N-1?'Arrived':S.parked[i]?'Parked':
    protectedSpeed?'Slip alert · speed cap':moving?'Turning':'Tracking route';
  put('mode',mode);$('mode').className='mode'+(protectedSpeed?' caution':'');
  put('sample','Sample '+(i+1)+' / '+N);
  put('bearing','Yaw '+number(deg(S.yaw[i]),1)+'°');
  put('surfaceKey',$('layer').value==='slope'?'Slope · warmer is steeper':'Elevation · 0.1 m contours');
  put('speed',number(S.speed[i])+' m/s');put('distance',number(S.path[i])+' m');
  put('used',number(.75-S.wh[i],3)+' Wh');put('margin',number(S.margin[i],3)+' m');
  put('trueXY',xy(x,y));put('estXY',ex===null?'Awaiting fix':xy(ex,ey));
  put('error',ex===null?'—':number(hypot(x-ex,y-ey)*100,1)+' cm');
  put('attitude',number(deg(S.pitch[i]),1)+'° / '+number(deg(S.roll[i]),1)+'°');
  put('gyro',number(S.sensor_gyro[i],3)+' rad/s');put('accel',number(S.sensor_ax[i],3)+' m/s²');
  const range=min(...S.rays[i]);
  put('range',range>=4?'≥ 4.00 m':number(range)+' m');
  const pct=100*S.wh[i]/.75;
  put('battery',number(pct,1)+'% / '+number(S.power[i],1)+' W');$('bar').style.width=pct+'%';
  for(const wheel of axes){
    const value=S['omega_'+wheel][i],r=results[wheel];
    r.label.textContent=number(value);
    r.fill.style.width=min(100,abs(value)/3.2*100)+'%';
    r.fill.style.background=value<0?amber:teal;
    r.label.title='Normal load '+number(S['normal_'+wheel][i])+' N';
  }
  for(const part of ['rocker','bogie']){
    put(part+'s',number(deg(S[part+'_l'][i]))+'° / '+number(deg(S[part+'_r'][i]))+'°');
  }
  put('time',number(t)+' s');$('seek').value=i;
  $('seek').setAttribute('aria-valuetext',number(t)+' seconds, '+mode);
  $('prev').disabled=i===0;$('next').disabled=i===N-1;
  scene('stage');scene('mini',true);timeline();
}
function buttons(){
  const label=running?'Pause':frame===N-1?'Replay':'Play';
  put('play',label);$('play').setAttribute('aria-label',label+' recording');
}
function halt(){
  running=false;cancelAnimationFrame(timer);buttons();
}
function seek(i){
  if(!Number.isFinite(i))return;
  frame=clamp(round(i),0,N-1);halt();draw();
}
function tick(now){
  if(!running)return;
  const at=clamp(floor(start+(now-reference)*Number($('rate').value)/50),0,N-1);
  if(at!==frame){frame=at;draw()}
  if(frame===N-1)halt();else timer=requestAnimationFrame(tick);
}
function rebase(){reference=performance.now();start=frame}
function play(){
  if(running){halt();return}
  if(frame===N-1)seek(0);
  running=true;rebase();buttons();timer=requestAnimationFrame(tick);
}
function changeCamera(value){
  const cameras=['chase','orbit','map'];
  if(!cameras.includes(value))throw new Error('Unknown camera');
  camera=value;
  for(const id of cameras)$(id).setAttribute('aria-pressed',String(id===value));
  scene('stage');
}
for(const id of ['chase','orbit','map'])$(id).onclick=()=>changeCamera(id);
$('scan').onchange=$('layer').onchange=draw;
$('prev').onclick=()=>seek(frame-1);$('next').onclick=()=>seek(frame+1);
$('home').onclick=()=>seek(0);$('play').onclick=play;
$('seek').oninput=()=>seek(Number($('seek').value));$('rate').onchange=rebase;
$('about').onclick=()=>{halt();$('info').showModal()};$('close').onclick=()=>$('info').close();
const cues=[
  ['First fix',S.est_x.findIndex(x=>x!==null)],
  ['Slip alert',S.slip_alert.indexOf(1)],
  ['Corner',S.yaw.findIndex(a=>a>=PI/4)],
  ['Parked',S.parked.lastIndexOf(0)+1]
];
for(const [name,index] of cues){
  if(index<0||index>=N)throw new Error('Missing event '+name);
  const b=document.createElement('button'),time=document.createElement('span');
  time.textContent=number(S.t[index])+' s';b.append(time,name);
  b.onclick=()=>seek(index);$('events').append(b);
}
document.addEventListener('keydown',event=>{
  if($('info').open||event.altKey||event.metaKey||event.ctrlKey||
       ['INPUT','SELECT','TEXTAREA'].includes(event.target.tagName))return;
  if(event.code==='Space'){
    if(event.target.tagName==='BUTTON')return;
    if(!event.repeat)play();
  }else if(event.key==='ArrowRight')seek(frame+1);
  else if(event.key==='ArrowLeft')seek(frame-1);
  else if(event.key==='Home')seek(0);
  else if(event.key==='End')seek(N-1);
  else return;
  event.preventDefault();
});
document.addEventListener('visibilitychange',()=>{if(document.hidden)halt()});
window.addEventListener('resize',draw);
if(window.ResizeObserver)new ResizeObserver(draw).observe($('stage'));
window.selene5=Object.freeze({
  seek:seconds=>seek((seconds-S.t[0])/.05),camera:changeCamera,
  get sample(){return frame+1},get time(){return S.t[frame]},get playing(){return running}
});
buttons();draw();
</script>
</body>
</html>
"""


def build():
    result=HTML.replace('__PAYLOAD__',payload())
    assert result.count('<script>')==1 and result.count('</script>')==1
    assert '<script src' not in result and 'fetch(' not in result and '__PAYLOAD__' not in result
    return result


if __name__=='__main__':
    path=ROOT/'docs/selene5.html'
    path.write_text(build(),encoding='utf-8')
    print(path.name, path.stat().st_size, 'bytes')
