'use strict';
(() => {
  const el=id=>document.getElementById('nav-'+id);
  const dialog=el('dialog');
  if (!dialog) return;
  let selected, timer, expires, active, version=0, busy=false;
  async function send(data,summary=false) {
    const controller=new AbortController(), timeout=setTimeout(()=>controller.abort(),21000);
    try {
      const res=await fetch('/ragepilot/navigation'+(summary?'?summary=1':''),{
        cache:'no-store',signal:controller.signal,
        ...(data?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(data)}:{})
      });
      const value=await res.json();
      if (!res.ok) throw Error(value.error || 'Navigation is unavailable.');
      return value;
    } finally {clearTimeout(timeout);}
  }
  function distance(m) {
    const metric=document.body.dataset.cruiseUnits==='km/h';
    if (metric) return m>=1000?(m/1000).toFixed(1)+' km':m+' m';
    return m>=160.934?(m/1609.34).toFixed(1)+' mi':Math.round(m*3.28084)+' ft';
  }
  function choices(id,title,places) {
    const box=el(id);
    box.replaceChildren();
    if (!places?.length) return;
    const h=document.createElement('small');
    h.textContent=title;
    box.append(h);
    for(const place of places) {
      const b=document.createElement('button');
      b.type='button';
      b.textContent=(place.label?place.label.toUpperCase()+' · ':'')+place.place_name;
      b.onclick=()=>{
        selected=place;
        el('choice').textContent=place.place_name;
        el('pick').hidden=false;
        el('start').textContent=active?'Replace route':'Start route';
        el('start').focus();
      };
      box.append(b);
    }
  }
  function hideGuide() {
    clearTimeout(expires);
    el('cue').hidden=true;
    el('cue').textContent='';
    el('directions').textContent=active?'Waiting for route update…':'';
  }
  function render(info) {
    active=info.active;
    el('current').hidden=!active;
    el('dest').textContent=active?.place_name || '';
    el('open').classList.toggle('routing',!!active);
    if (info.keys) {
      el('config').textContent=info.keys.from_environment?'Server key':Object.values(info.keys).some(Boolean)?'Configured':'Needed';
      choices('saved','SAVED & RECENT',info.saved);
    }
    hideGuide();
    if (!active) return;
    const g=info.guidance;
    let text=g?.status || 'Waiting for an active drive and GPS';
    if (g?.instruction) {
      text=g.arrived?'Arrived':distance(g.distance)+' · '+g.instruction;
      const remaining=distance(g.remaining)+' · '+Math.max(1,Math.round(g.seconds/60))+' min';
      el('directions').textContent=text+(g.arrived?'':' · '+remaining);
      el('cue').textContent=text;
    } else {
      el('directions').textContent=text;
      el('cue').textContent='Navigation · '+text;
    }
    el('cue').hidden=false;
    expires=setTimeout(hideGuide,2400);
  }
  function schedule() {
    clearTimeout(timer);
    if (!document.hidden && active) timer=setTimeout(()=>load(true),1000);
  }
  async function load(summary) {
    if (busy || document.hidden) return;
    const n=++version;
    try {
      const data=await send(null,summary);
      if (version===n) render(data);
    } catch(e) {
      if (n===version) {
        hideGuide();
        if (dialog.open) el('note').textContent=e.message;
      }
    } finally {if (version===n) schedule();}
  }
  function open() {
    dialog.showModal();
    el('note').textContent='';
    load(false);
  }
  async function apply(body,keys=false) {
    if (busy) return;
    busy=true;
    version++;
    const note=el(keys?'key-note':'note');
    note.textContent='Working…';
    for (const b of dialog.querySelectorAll('button:not(#nav-close)')) b.disabled=true;
    try {
      const data=await send(body);
      note.textContent='';
      if (data.checks) {
        note.textContent=data.checks.map(([name,status])=>name+' · '+status).join('  /  ');
      } else if (data.results) {
        choices('results','RESULTS',data.results);
      } else {
        render(data);
        if (keys) note.textContent='Public key saved.';
        else {
          el('query').value='';
          choices('results');
          el('pick').hidden=true;
          if (body.destination) {
            dialog.close();
            location.hash='drive';
          }
        }
      }
    } catch(e) {note.textContent=e.message;}
    finally {
      busy=false;
      for (const b of dialog.querySelectorAll('button')) b.disabled=false;
      schedule();
    }
  }
  el('open').onclick=el('settings').onclick=el('cue').onclick=open;
  el('close').onclick=()=>dialog.close();
  dialog.onclose=()=>{el('token').value='';el('pick').hidden=true;selected=null;};
  el('query').oninput=()=>{el('pick').hidden=true;choices('results');};
  el('search').onsubmit=e=>{e.preventDefault();apply({search:el('query').value.trim()});};
  el('start').onclick=()=>{if (selected) apply({destination:selected});};
  el('stop').onclick=()=>apply({action:'stop'});
  el('test').onclick=()=>apply({action:'test'},true);
  el('key').onsubmit=e=>{
    e.preventDefault();
    const token=el('token').value.trim();
    el('token').value='';
    apply({public:token},true);
  };
  document.addEventListener('visibilitychange',()=>{
    if (document.hidden) {clearTimeout(timer);hideGuide();el('token').value='';}
    else load(true);
  });
  load(true);
})();
