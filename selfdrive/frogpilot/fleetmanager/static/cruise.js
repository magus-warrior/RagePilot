'use strict';
(() => {
  const el=id=>document.getElementById('max-'+id);
  const dialog=el('dialog'), speed=el('speed'), submit=el('set');
  let session=0, timer, unit, proposed;
  const message=text=>{el('state').textContent=text;};
  function show(...ids) {
    for (const child of dialog.querySelector('.actions').children) child.hidden=!ids.includes(child.id.slice(4));
  }
  function presets(values, choose) {
    const group=el('presets');
    group.replaceChildren();
    for (const n of values) {
      const b=document.createElement('button');
      b.textContent=n+' '+unit;
      b.setAttribute('aria-pressed',String(n===proposed));
      b.onclick=()=>{
        for (const other of group.children) other.setAttribute('aria-pressed',String(other===b));
        choose(n);
      };
      group.append(b);
    }
  }
  async function send(body) {
    const response=await fetch('/ragepilot/cruise',{method:'POST',cache:'no-store',
      headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
    const data=await response.json();
    if (!response.ok) throw Error(data.error);
    return data;
  }
  async function run(body) {
    const id=++session, started=performance.now();
    clearTimeout(timer);
    show();
    if (!body.token) message(body.ticket?'Checking MAX…':'Checking device…');
    let data;
    try {data=await send(body);}
    catch (e) {
      if (id!==session) return;
      message(e.message || 'Status unknown. Check MAX on the device.');
      show('refresh');return;
    }
    if (id!==session) return;
    if (data.code || data.waiting) {
      if (data.code) message('On the comma’s Overview, approve cruise MAX only if the code matches · '+data.code);
      timer=setTimeout(()=>run({token:data.token || body.token}),450);
    } else if (!data.paired) {
      message('While offroad, tap the top-left settings icon on the comma. Leave Overview open. Pair to allow dashcam access, API settings and cruise changes from this browser for 30 days. This replaces the previous pairing.');
      show('pair');
    } else if (data.applied) {
      message('MAX set to '+body.speed+' '+body.unit+'.');
      show('refresh');
    } else if (!data.available) {
      message('Paired. Speed selection requires active Camry cruise, Speed Limit Controller and steady driving data.');
      show('refresh','forget');
    } else {
      const factor=unit==='mph'?1.609344:1;
      const current=Math.round(data.current/factor);
      speed.replaceChildren(new Option('Choose speed',''));
      for (let n=1;n<=145;n++) {
        const kph=Math.round(n*factor*10)/10;
        if (n!==current && kph>=data.low && kph<=data.high) speed.add(new Option(n+' '+unit,n));
      }
      speed.value=String(proposed || '');
      speed.onchange=()=>{
        submit.disabled=!speed.value;
        submit.textContent=speed.value?'Set '+speed.value+' '+unit:'Set MAX';
      };
      speed.onchange();
      message('Current MAX · '+current+' '+unit+'. '+(proposed && !speed.value?'Requested speed outside available choices. ':'')+'Confirm within eight seconds.');
      const options=Array.from(speed.options).slice(1).map(o=>Number(o.value));
      const quick=options.filter(n=>n%5===0 || Math.abs(current-n)===1);
      presets(quick.length?quick:options,n=>{speed.value=String(n);speed.onchange();});
      show('presets','speed','set','forget');
      const expire=()=>{show('refresh');message('Selection expired. Refresh for current choices.');};
      const remaining=8000-(performance.now()-started);
      if (remaining<=0) return expire();
      timer=setTimeout(expire,remaining);
      submit.onclick=()=>{
        if (!speed.value || document.hidden || session!==id || performance.now()-started>=8000) return expire();
        run({ticket:data.ticket,speed:Number(speed.value),unit});
      };
    }
  }
  dialog.onclose=()=>{session++;clearTimeout(timer);};
  el('close').onclick=()=>dialog.close();
  el('pair').onclick=()=>run({action:'pair'});
  el('forget').onclick=()=>run({action:'forget'});
  el('refresh').onclick=()=>{proposed=null;run({action:'choices'});};
  document.addEventListener('visibilitychange',()=>{if(document.hidden && dialog.open) dialog.close();});
  window.openCruise=(units,requested)=>{
    unit=units;proposed=requested;
    dialog.showModal();
    if (document.body.hasAttribute('data-screenless')) {
      const preview=n=>message((n?n+' '+unit+' · ':'')+'Dashcam mode. Cruise unchanged.');
      presets(unit==='mph'?[25,35,45,55,60,65,70,75]:[30,50,60,80,90,100,110,120],preview);
      preview(requested);
      el('help').textContent='Preview only. No speed is sent or saved for later.';
      el('controls').onclick=()=>{dialog.close();document.getElementById('hal-close')?.click();location.hash='controls';};
      show('presets','controls');
      return;
    }
    if (location.protocol!=='https:' || location.port!=='8443') {
      message('Open the trusted cockpit, then tap Cruise to pair or set MAX.');
      el('secure').href='https://'+location.hostname+':8443/';
      show('secure');return;
    }
    run({action:'choices'});
  };
})();
