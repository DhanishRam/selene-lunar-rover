(() => {
  'use strict';
  const byId = id => document.getElementById(id);
  const recordings = window.SELENE_REPLAYS;
  const guide = byId('guide');
  let playing = false;
  byId('help').onclick = () => { stop(); guide.showModal(); };
  if (!recordings?.length) {
    byId('missing').hidden = false;
    return;
  }

  const map = byId('map'), ctx = map.getContext('2d');
  const atlas = document.createElement('canvas');
  const mission = byId('mission'), scrub = byId('scrub'), speed = byId('speed');
  const play = byId('play'), events = byId('events'), truth = byId('truth');
  let flight, tick, position, lastTime, animation;
  const small = matchMedia('(max-width:640px)');
  let lastEvent = -1, currentPlan, unit, east, north;
  const W = 1200, H = 800, scale = 1.5;
  atlas.width = map.width = W * scale;
  atlas.height = map.height = H * scale;
  const mint = '#78fbd8', gold = '#ffcf56', ink = '#102932';
  const modes = {
    drive:'Driving', slow:'Slowing', brake:'Braking', replan:'Replanning',
    relocalise:'Relocalising', arrive:'Stopped', abort:'Stopped'
  };
  const outcomes = {
    success:'Goal reached', abort:'Mission aborted', collision:'Contact detected',
    timeout:'Time limit', offTarget:'Stopped off target'
  };
  const reasons = {
    'waypoint':'Following waypoints', 'clear detour':'Detour planned',
    'obstruction sensed':'Obstacle detected', 'goal stop':'Braking at goal',
    'await two consistent fixes':'Waiting for two consistent fixes'
  };
  const reasonText = e => reasons[e.reason] || e.reason.charAt(0).toUpperCase() + e.reason.slice(1);
  const timestamp = i => {
    const centis = Math.round(i * flight.dt * 100);
    const pad = n => String(n).padStart(2,'0');
    return pad(Math.floor(centis/6000)) + ':' + pad(Math.floor(centis/100)%60) + '.' + pad(centis%100);
  };

  // Smooth the recorded metre grid for display only. Gradients light the
  // relief from the north-west, with isolines at 0.10 m elevation intervals.
  function terrain() {
    const a = atlas.getContext('2d');
    const z = flight.z, rows = z.length, cols = z[0].length;
    unit = Math.min(W/cols,H/rows);
    east = x => (x-(cols-1)/2)*unit+W/2;
    north = y => H/2-(y-(rows-1)/2)*unit;
    const image = a.createImageData(atlas.width,atlas.height);
    const values = new Float32Array(atlas.width*atlas.height);
    function smooth(p,q,r,s,t) {
      return q+.5*t*((r-p)+t*((2*p-5*q+4*r-s)+t*(3*(q-r)+s-p)));
    }
    const clamp = (x,n) => Math.max(0,Math.min(n-1,x));
    const sampleX = new Float32Array(rows*atlas.width);
    for (let y=0; y<rows; y++) {
      for (let i=0; i<atlas.width; i++) {
        const x = (i/scale-east(0))/unit, j = Math.floor(x);
        const v = dx => z[y][clamp(j+dx,cols)];
        sampleX[y*atlas.width+i] = smooth(v(-1),v(0),v(1),v(2),x-j);
      }
    }
    const width = atlas.width;
    for (let y=0; y<atlas.height; y++) {
      const v = (north(0)-y/scale)/unit, j = Math.floor(v);
      const offset = dy => clamp(j+dy,rows)*width;
      const p = offset(-1), q = offset(0), r = offset(1), s = offset(2);
      for (let x=0; x<width; x++) {
        values[y*width+x] = smooth(sampleX[p+x],sampleX[q+x],sampleX[r+x],sampleX[s+x],v-j);
      }
    }
    let grain = 17;
    for (let i=0; i<values.length; i++) {
      const h = values[i];
      const dx = (h - (values[i-1] ?? h))*unit*scale;
      const dy = (h - (values[i-width] ?? h))*unit*scale;
      const slope = Math.sqrt(dx*dx+dy*dy);
      const contour = Math.abs(h-Math.round(10*h)/10)*unit*scale/(slope+.001);
      grain = (Math.imul(1664525,grain)+1013904223)>>>0;
      const light = (dx+dy)*95/Math.sqrt(1+3*slope*slope)+h*18+
        (grain/4294967296-.5)*11+Math.max(0,1-contour/1.7)*36;
      image.data[i*4] = Math.max(10,47+light*.89);
      image.data[i*4+1] = Math.max(26,72+light);
      image.data[i*4+2] = Math.max(35,83+light*1.04);
      image.data[i*4+3] = 255;
    }
    a.putImageData(image,0,0);
    a.setTransform(scale,0,0,scale,0,0);
    a.lineWidth=1; a.strokeStyle='#c2e0e833'; a.beginPath();
    for (let x=0; x<cols; x+=4) { a.moveTo(east(x),0); a.lineTo(east(x),H); }
    for (let y=0; y<rows; y+=4) { a.moveTo(0,north(y)); a.lineTo(W,north(y)); }
    a.stroke();

    // Draw each surveyed blocked cell once. Discoveries are painted per tick.
    const hatch = document.createElement('canvas');
    hatch.width=hatch.height=9;
    const b=hatch.getContext('2d');
    b.fillStyle='#0e1f2bc9'; b.fillRect(0,0,9,9);
    b.strokeStyle='#94acb681'; b.lineWidth=1.5;
    b.beginPath(); b.moveTo(0,9); b.lineTo(9,0); b.stroke();
    a.fillStyle=a.createPattern(hatch,'repeat'); a.strokeStyle='#c8dae24a';
    flight.blocked.forEach((row,y)=>row.forEach((blocked,x)=>{
      if (!blocked) return;
      const left=east(x)-unit/2, top=north(y)-unit/2;
      a.fillRect(left,top,unit,unit);
      a.strokeRect(left+.5,top+.5,unit-1,unit-1);
    }));
    a.fillStyle='#f5fdfc'; a.strokeStyle='#f5fdfc'; a.lineWidth=3;
    a.font=small.matches?'600 31px system-ui':'600 21px system-ui'; a.textAlign='center';
    a.fillText('N',61,64);
    a.beginPath(); a.moveTo(61,73); a.lineTo(73,109); a.lineTo(61,101); a.lineTo(49,109); a.fill();
    a.beginPath(); a.moveTo(50,H-57); a.lineTo(50,H-49); a.lineTo(50+unit*5,H-49);
    a.lineTo(50+unit*5,H-57); a.stroke();
    a.fillText('5 m',50+unit*2.5,H-62);
  }

  function route(points,offset,color,width,dashes=[]) {
    if (!points.length) return;
    ctx.beginPath();
    if (points === flight.rows) ctx.moveTo(east(flight.start[0]),north(flight.start[1]));
    const count = points === flight.rows ? tick : points.length;
    for (let k=0;k<count;k++) ctx.lineTo(east(points[k][offset]),north(points[k][offset+1]));
    ctx.strokeStyle='#0d192bb3'; ctx.lineWidth=width+3; ctx.stroke();
    ctx.setLineDash(dashes); ctx.strokeStyle=color; ctx.lineWidth=width; ctx.stroke();
    ctx.setLineDash([]);
  }

  function marker(at,label,goal) {
    const x=east(at[0]),y=north(at[1]);
    ctx.save(); ctx.translate(x,y);
    ctx.fillStyle=ink; ctx.strokeStyle='white'; ctx.lineWidth=3;
    ctx.beginPath(); ctx.arc(0,0,goal?13:9,0,Math.PI*2); ctx.fill(); ctx.stroke();
    if (goal) {
      ctx.fillStyle='white'; ctx.beginPath(); ctx.arc(0,0,5,0,Math.PI*2); ctx.fill();
    }
    if (small.matches) ctx.scale(1.6,1.6);
    ctx.font='600 20px system-ui'; ctx.textAlign='center';
    ctx.fillStyle='#091e29dc'; ctx.beginPath(); ctx.roundRect(-37,32,74,32,6); ctx.fill();
    ctx.fillStyle='white'; ctx.fillText(label,0,55);
    ctx.restore();
  }

  function drawMap(row) {
    ctx.setTransform(scale,0,0,scale,0,0);
    ctx.drawImage(atlas,0,0,W,H);
    ctx.lineJoin='round'; ctx.lineCap='round';
    for (const [x,y] of currentPlan.panel) {
      ctx.fillStyle='#ff9865'; ctx.strokeStyle='#4b250e'; ctx.lineWidth=2;
      ctx.fillRect(east(x)-unit*.46,north(y)-unit*.46,unit*.92,unit*.92);
      ctx.strokeRect(east(x)-unit*.46,north(y)-unit*.46,unit*.92,unit*.92);
    }
    route(currentPlan.path,0,'#f5fcff',small.matches?6:4,[12,12]);
    route(flight.rows,0,mint,small.matches?10:6);
    if (truth.checked) route(flight.rows,3,gold,small.matches?5:3);
    marker(flight.start,'Start',false); marker(flight.goal,'Goal',true);
    // Enlarged rover glyph, facing east at zero heading.
    ctx.save();
    ctx.translate(east(row?.[0] ?? flight.start[0]),north(row?.[1] ?? flight.start[1]));
    if (small.matches) ctx.scale(1.3,1.3);
    ctx.rotate(-(row?.[2] ?? 0));
    ctx.strokeStyle=mint; ctx.fillStyle='#6affd420'; ctx.lineWidth=2;
    ctx.beginPath(); ctx.arc(0,0,29,0,2*Math.PI); ctx.fill(); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(39,0); ctx.lineTo(27,-7); ctx.lineTo(27,7); ctx.fillStyle=mint; ctx.fill();
    ctx.fillStyle=ink; ctx.strokeStyle='#dcfffa';
    for (const x of [-13,0,13]) for (const y of [-14,14]) {
      ctx.fillRect(x-5,y-4,10,8); ctx.strokeRect(x-5,y-4,10,8);
    }
    ctx.fillStyle=mint; ctx.strokeStyle=ink; ctx.lineWidth=2;
    ctx.fillRect(-16,-10,32,20); ctx.strokeRect(-16,-10,32,20);
    ctx.fillStyle=ink; ctx.fillRect(8,-6,4,12); ctx.fillRect(-12,-6,12,12);
    ctx.restore();
    if (truth.checked && row) {
      ctx.strokeStyle=gold; ctx.lineWidth=3; ctx.beginPath();
      ctx.arc(east(row[3]),north(row[4]),7,0,2*Math.PI);ctx.stroke();
    }
    map.setAttribute('aria-label','Estimated position '+
      (row?.[0] ?? flight.start[0]).toFixed(2)+' m east, '+
      (row?.[1] ?? flight.start[1]).toFixed(2)+' m north. '+
      currentPlan.panel.length+' discovered cells. '+(currentPlan.path.length?'Route shown.':'Route unavailable.'));
  }

  function updateEvents(index) {
    if (index===lastEvent) return;
    lastEvent=index;
    const e=flight.events[index];
    const mode = modes[e?.mode] || e?.mode || 'At launch';
    const end = tick===flight.rows.length;
    byId('mode').textContent = end ? outcomes[flight.outcome] || flight.outcome : mode;
    byId('reason').textContent = e ? reasonText(e) : 'Ready for playback';
    byId('mode').parentNode.classList.toggle('attention',end ? flight.outcome!=='success' :
      ['brake','slow','abort','relocalise'].includes(e?.mode));
    byId('count').textContent=(index+1)+' of '+flight.events.length;
    events.replaceChildren();
    for (let i=index;i>=0;i--) {
      const ev=flight.events[i], item=document.createElement('li'), button=document.createElement('button');
      const time=document.createElement('span');
      time.textContent=timestamp(ev.tick);
      button.append(time,reasonText(ev));
      if (i===index) button.setAttribute('aria-current','true');
      button.onclick=()=>seek(ev.tick);
      item.append(button); events.append(item);
    }
    events.scrollTop=0;
  }

  function render(i) {
    const previous=tick;
    tick=i;
    const row=flight.rows[tick-1], end=tick===flight.rows.length;
    // Prefix selection works identically for forward play and backward seeks.
    currentPlan=flight.plans.findLast(p=>p.tick<=tick);
    const eventIndex=flight.events.findLastIndex(e=>e.tick<=tick);
    if (end || previous===flight.rows.length) lastEvent=-2;
    updateEvents(eventIndex);
    drawMap(row);
    const wh=row?.[6] ?? flight.startWh, fraction=wh/flight.capacity;
    byId('energy').textContent=wh.toFixed(3)+' Wh';
    byId('charge').textContent=(100*fraction).toFixed(1)+'%';
    byId('fill').style.width=Math.max(0,Math.min(100,fraction*100))+'%';
    byId('fill').style.background=fraction<=flight.reserve?'var(--warn)':'';
    for (const [id,col,units] of [['power',7,'W'],['velocity',8,'m/s'],['gap',9,'m'],['margin',10,'m']]) {
      const value=row ? (Math.abs(row[col])<.005?'0.00':row[col].toFixed(2)) : '—';
      byId(id).innerHTML=value+' <small>'+units+'</small>';
    }
    const safe=byId('safe');
    safe.textContent=!row?'Awaiting motion':row[9]<=0?'Contact detected':row[9]<row[10]?'Below margin':'Margin met';
    safe.parentNode.classList.toggle('warn',!!row && row[9]<row[10]);
    byId('slip').hidden=!row?.[11];
    byId('truthKey').hidden=!truth.checked;
    byId('clock').textContent=timestamp(tick);
    byId('prev').disabled=byId('reset').disabled=tick===0;
    byId('next').disabled=end;
    scrub.value=tick;
    scrub.setAttribute('aria-valuetext',(tick*flight.dt).toFixed(2)+' seconds');
    scrub.style.setProperty('--time',100*tick/flight.rows.length+'%');
  }

  function seek(i) {
    stop();
    position=Math.max(0,Math.min(flight.rows.length,i));
    render(position);
  }

  function load(index,preview=false) {
    flight=recordings[index];
    byId('seed').textContent='Map seed '+flight.seed;
    byId('source').textContent=flight.revision+' · MATLAB · '+(1/flight.dt).toFixed(0)+' Hz';
    byId('duration').textContent=timestamp(flight.rows.length);
    byId('reserve').style.left=100*flight.reserve+'%';
    truth.checked=false; lastEvent=-2;
    scrub.max=flight.rows.length;
    const marks=byId('marks');
    marks.replaceChildren();
    for (const e of flight.events) {
      const mark=document.createElement('i');
      mark.style.left=100*e.tick/flight.rows.length+'%';
      marks.append(mark);
    }
    terrain();
    const reroutes=flight.events.filter(e=>e.mode==='replan');
    const distance=e=>Math.abs(e.tick-flight.rows.length/2);
    const keyframe=reroutes.sort((a,b)=>distance(a)-distance(b))[0];
    seek(preview && keyframe ? keyframe.tick : 0);
  }

  function stop() {
    if (!playing) return;
    cancelAnimationFrame(animation);
    playing=false;
    play.classList.remove('playing');
    play.setAttribute('aria-label','Play');
  }
  function frame(time) {
    const elapsed=Math.max(0,time-lastTime)/1000;
    lastTime=time;
    position=Math.min(flight.rows.length,position+elapsed*Number(speed.value)/flight.dt);
    const i=Math.floor(position);
    if (i!==tick) render(i);
    if (i===flight.rows.length) stop();
    else animation=requestAnimationFrame(frame);
  }
  function toggle() {
    if (playing) { stop(); return; }
    if (tick===flight.rows.length) seek(0);
    playing=true;
    play.classList.add('playing');
    play.setAttribute('aria-label','Pause');
    lastTime=performance.now();
    animation=requestAnimationFrame(frame);
  }

  recordings.forEach((d,i)=>mission.add(new Option(d.label,i)));
  mission.onchange=()=>load(mission.selectedIndex);
  play.onclick=toggle;
  byId('reset').onclick=()=>seek(0);
  byId('prev').onclick=()=>seek(flight.events.findLast(e=>e.tick<tick)?.tick ?? 0);
  byId('next').onclick=()=>seek(flight.events.find(e=>e.tick>tick)?.tick ?? flight.rows.length);
  scrub.oninput=()=>seek(Number(scrub.value));
  truth.onchange=()=>render(tick);
  small.addEventListener('change',()=>{ terrain(); render(tick); });
  document.addEventListener('visibilitychange',()=>{ if (document.hidden) stop(); });
  document.addEventListener('keydown',e=>{
    if (guide.open || e.altKey || e.ctrlKey || e.metaKey || e.target.matches('input,select')) return;
    if (e.code==='Space' && !e.target.matches('button')) toggle();
    else if (e.key==='ArrowLeft') seek(tick-1);
    else if (e.key==='ArrowRight') seek(tick+1);
    else if (e.key==='Home') seek(0);
    else if (e.key==='End') seek(flight.rows.length);
    else return;
    e.preventDefault();
  });
  if (matchMedia('(prefers-reduced-motion: reduce)').matches) speed.value='1';
  byId('app').hidden=false;
  load(0,true);
})();
