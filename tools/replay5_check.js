// CPU-only tests of the shipped HTML script. No network, browser, or WebGL required.
// From project root use node tools/replay5_check.js, or the Swift runner on macOS.
(function(){
'use strict';
const html=typeof inputHTML==='string'?inputHTML:
  typeof require==='function'?require('fs').readFileSync('docs/selene5.html','utf8'):
  readFile('docs/selene5.html');
const ok=(test,message)=>{if(!test)throw Error(message)};
const finite=(...v)=>ok(v.every(Number.isFinite),'Non-finite canvas coordinate');
const target={};
let frames=0,paths=0,clock=0,serial=0,raf=new Map(),record=false,operations=[];
const sizes={mini:[310,192],stage:[960,480],chart:[910,53]};
class Context {
  constructor(id){this.id=id;this.dash=[]}
  setTransform(...a){finite(...a)}
  clearRect(...a){finite(...a);if(this.id==='stage'){frames++;if(record)operations=[]}}
  createLinearGradient(...a){finite(...a);return {line:a,stops:[],addColorStop(t,v){this.stops.push([t,v])}}}
  fillRect(...a){finite(...a);this.emit(['rect',a,this.fillStyle])}
  beginPath(){this.path=[];paths++}
  closePath(){this.path.push(['close'])}
  arc(...a){finite(...a);ok(a[2]>=0,'Negative radius');this.path.push(['arc',...a])}
  moveTo(...a){finite(...a);this.path.push(['move',...a])}
  lineTo(...a){finite(...a);this.path.push(['line',...a])}
  setLineDash(a){this.dash=a}
  emit(command){if(record&&this.id==='stage')operations.push(command)}
  fill(){ok(!String(this.fillStyle).includes('NaN'),'Bad colour');this.emit(['fill',this.path,this.fillStyle])}
  stroke(){ok(this.lineWidth>0,'Bad width');this.emit(['stroke',this.path,this.strokeStyle,this.lineWidth,this.dash])}
  fillText(text,x,y){finite(x,y);this.emit(['text',text,x,y,this.fillStyle,this.textAlign])}
  strokeText(_,x,y){finite(x,y)}
}
class Element {
  constructor(tag,id){this.id=id;this.tagName=tag.toUpperCase();this.children=[];this.style={};this.attrs={};this.open=false;
    if(tag==='canvas')this.c=new Context(id)}
  append(...el){this.children.push(...el)}
  setAttribute(k,v){this.attrs[k]=String(v)}
  getBoundingClientRect(){const [width,height]=sizes[this.id];return {width,height}}
  getContext(key){ok(key==='2d','Unknown canvas type');return this.c}
  showModal(){this.open=true}
  close(){this.open=false}
}
const events={};
const listen=(k,v)=>{events[k]=v};
const key=(code,tagName='BODY')=>events.keydown({key:code,code,target:{tagName},preventDefault(){}});
const global=globalThis;
global.window={devicePixelRatio:2,addEventListener:listen};
global.document={hidden:false,createElement:tag=>new Element(tag),
  getElementById:id=>{ok(id in target,'Unexpected element '+id);return target[id]},addEventListener:listen};
const ids=/<([a-zA-Z0-9]+)\b[^>]*\bid="([^"]+)"/g;let match;
while((match=ids.exec(html))!==null){
  ok(!(match[2] in target),'Duplicate ID '+match[2]);target[match[2]]=new Element(match[1],match[2]);
}
target.rate.value='1';target.layer.value='height';target.scan.checked=true;
Object.defineProperty(global,'performance',{value:{now:()=>clock},configurable:true});
global.requestAnimationFrame=fn=>{raf.set(++serial,fn);return serial};
global.cancelAnimationFrame=id=>raf.delete(id);
const fire=dt=>{clock+=dt;const waiting=[...raf.values()];raf.clear();waiting.forEach(f=>f(clock))};
const script=html.match(/<script>([\s\S]*?)<\/script>/);
ok(script,'Missing script');ok(!/<script\s+src=|fetch\(|XMLHttpRequest|<link\s+|<img\s+|@import\s+/i.test(html),'External runtime resource');
(0,eval)(script[1]);
const api=window.selene5;
ok(api.sample===1&&api.time===.05&&!api.playing&&target.prev.disabled,'Incorrect initial state');
ok(target.estXY.textContent==='Awaiting fix'&&target.error.textContent==='—','First estimates must be absent');
ok(target.events.children.length===4&&target.wheels.children.length===3,'Missing control rows');
for(const [index,t] of [.5,.75,29.45,40.85].entries()){
  target.events.children[index].onclick();ok(api.time===t,'Wrong event '+index);
}
ok(target.mode.textContent==='Parked','Parking cue');
target.home.onclick();target.next.onclick();ok(api.sample===2,'Step forward');target.prev.onclick();ok(api.sample===1,'Step back');
target.seek.value='9';target.seek.oninput();ok(api.sample===10&&api.time===.5&&target.error.textContent!=='—','Slider');
key('Space');ok(api.playing,'Playback failed to start');fire(300);ok(api.sample===16,'Playback clock');
target.rate.value='4';target.rate.onchange();fire(100);ok(api.sample===24,'Rate change');
target.play.onclick();ok(!api.playing&&raf.size===0,'Pause');
key('ArrowRight');key('ArrowLeft');ok(api.sample===24,'Arrow key step');
key('Home','SELECT');ok(api.sample===24,'Swallowed form input');
key('End');ok(api.sample===821&&target.next.disabled,'End of drive');
ok(target.time.textContent==='41.05 s'&&target.distance.textContent==='10.66 m','Recorded endpoint');
ok(target.used.textContent==='0.111 Wh'&&target.trueXY.textContent==='10.02, 14.78 m','Battery or pose');
target.play.onclick();ok(api.sample===1&&api.playing,'Replay');
target.about.onclick();ok(!api.playing&&target.info.open,'Dialog did not pause playback');
key('End');ok(api.sample===1,'Key shortcut behind dialog');target.close.onclick();ok(!target.info.open,'Dialog close');
api.seek(40.85);target.play.onclick();fire(500);
ok(!api.playing&&api.sample===821&&target.play.textContent==='Replay','End-of-stream stop');
target.play.onclick();document.hidden=true;events.visibilitychange();ok(!api.playing,'Hidden tab did not pause');
target.scan.checked=false;target.scan.onchange();target.layer.value='slope';target.layer.onchange();
for(const view of ['map','orbit','chase']){
  target[view].onclick();ok(target[view].attrs['aria-pressed']==='true','Camera selector');
  for(const size of [[330,310],[820,425],[1190,570],[0,0]]){sizes.stage=size;events.resize()}
}
target.scan.checked=true;target.layer.value='height';sizes.stage=[960,480];
api.seek(-1);ok(api.sample===1,'Clamp left');api.seek(Infinity);ok(api.sample===1,'Nonfinite seek');
api.seek(7100);ok(api.sample===821,'Clamp right');
for(let i=0;i<821;i++){
  if(i%100===0)api.camera(['chase','orbit','map'][(i/100)%3]);
  api.seek((i+1)/20);
  ok(api.sample===i+1,'Dropped sample '+i);
  for(const el of ['speed','margin','battery','error','attitude','trueXY','estXY','distance','used','gyro','accel','range','rockers','bogies']){
    ok(!/NaN|undefined|null|Infinity/.test(target[el].textContent),'Bad telemetry '+el+' at '+i);
  }
}
if(typeof saveStage==='function'){
  record=true;
  for(const [view,secs] of [['chase',25],['orbit',29.45],['map',40.85]]){
    api.camera(view);api.seek(secs);saveStage(view,JSON.stringify(operations));
  }
}
const summary='Replay checks passed for all 821 samples, four event jumps, three cameras, both terrain layers and playback controls. Rendered '+frames+' frames with '+paths+' paths in a simulated DOM.';
if(typeof console!=='undefined'&&typeof console.log==='function')console.log(summary);
else if(typeof print==='function')print(summary);
return summary;
})()
