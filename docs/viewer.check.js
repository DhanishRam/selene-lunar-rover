// Open index.html?check to exercise the real controls against the shipped logs.
// The check never writes files, starts a server or contacts a network.
(() => {
  if (!new URLSearchParams(location.search).has('check')) return;
  const get=id=>document.getElementById(id);
  const report=document.createElement('p');
  report.setAttribute('role','status');
  document.querySelector('main').prepend(report);
  function verify(ok,detail) {
    if (!ok) throw new Error(detail);
  }
  function select(i) {
    get('mission').selectedIndex=i;
    get('mission').dispatchEvent(new Event('change'));
  }
  function seek(i) {
    get('scrub').value=i;
    get('scrub').dispatchEvent(new Event('input'));
  }
  const recordings=window.SELENE_REPLAYS;
  const resume=get('scrub').value;
  try {
    recordings.forEach((d,i)=>{
      select(i);
      verify(get('scrub').value==='0' && get('truthKey').hidden,'Initial state');
      get('next').click();
      verify(+get('scrub').value===d.events[0].tick,'Next event');
      get('prev').click();
      verify(get('scrub').value==='0','Previous event');
      for (const p of d.plans) {
        seek(p.tick);
        const desc=get('map').getAttribute('aria-label');
        verify(desc.includes(' '+p.panel.length+' discovered cells.'),'Discovery count');
        verify(desc.includes(p.path.length?'Route shown':'Route unavailable'),'Active plan');
      }
      seek(d.rows.length);
      const end=d.rows.at(-1);
      verify(get('energy').textContent===end[6].toFixed(3)+' Wh','Final battery');
      verify(get('next').disabled,'End of playback');
      get('truth').click();
      verify(!get('truthKey').hidden,'Truth overlay');
      get('reset').click();
      verify(get('map').getAttribute('aria-label').includes(' 0 discovered cells.'),'Reset map');
    });
    select(0); seek(resume);
    get('play').click();
    verify(get('play').getAttribute('aria-label')==='Pause','Play');
    get('play').click();
    verify(get('play').getAttribute('aria-label')==='Play','Pause');
    report.textContent='Replay checks passed for '+recordings.length+' recordings.';
  } catch (err) {
    report.textContent='Replay check failed. '+err.message;
    throw err;
  }
})();
