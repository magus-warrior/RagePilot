'use strict';
(() => {
  const quickGroup=document.createElement('div');
  quickGroup.id='max-presets';
  quickGroup.hidden=true;
  document.querySelector('#max-dialog .actions').prepend(quickGroup);
  const el=id=>document.getElementById('max-'+id);
  const dialog=el('dialog'), speed=el('speed'), submit=el('set');
  let session=0, timer, unit, proposed;
  const message=text=>{el('state').textContent=text;};
  function show(...ids) {
    if (ids.length && !ids.includes('manual') && !ids.includes('secure') && !ids.includes('back')) ids.push('back');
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
  const screenless=document.body.hasAttribute('data-screenless');
  const actions=dialog.querySelector('.actions');
  function action(id,label,handler) {
    const button=document.createElement('button');
    button.id='max-'+id;
    button.textContent=label;
    button.onclick=handler;
    button.hidden=true;
    actions.append(button);
    return button;
  }
  action('manual','Set cruise',()=>{proposed=null;run({action:'choices'});});
  action('back','Back',menu);
  const controller=action('controller','Speed Limit Controller',()=>controllerState());
  async function controllerState(change) {
    const id=++session;
    clearTimeout(timer);
    show();
    message(change===undefined?'Checking Speed Limit Controller…':'Saving preference…');
    try {
      const response=await fetch('/ragepilot/controls',{cache:'no-store',redirect:'error',
        ...(change===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},
          body:JSON.stringify({speed_limit_controller:change})})});
      const state=await response.json();
      if (id!==session || !dialog.open) return;
      if (!response.ok) throw Error(state.error);
      const saved=state.values.speed_limit_controller, queued=state.queued?.speed_limit_controller;
      if (typeof saved!=='boolean') throw Error('Preference unavailable.');
      const next=!(queued??saved);
      const writable=state.writable || state.staging;
      const status='Speed Limit Controller is saved '+(saved?'on':'off')+'. ';
      message(status+(queued!==undefined?'Queued '+(queued?'on':'off')+' for offroad for up to 10 minutes.':
        writable?(state.writable?'Uses saved speed offsets.':'Changes queue for offroad for up to 10 minutes.'):
        state.notice || 'Change this setting offroad'+(screenless?' or queue it with cruise MAIN off.':'.')));
      controller.textContent=queued!==undefined?'Cancel queued change':(state.writable?'Turn ':'Queue ')+(next?'on':'off')+' Speed Limit Controller';
      controller.onclick=()=>{if (id===session && dialog.open && !document.hidden) controllerState(next);};
      show(...(writable?['controller']:[]),'back');
    } catch(e) {
      if (id!==session) return;
      message(e.message || 'Could not verify the preference.');
      show('back');
    }
  }
  function menu() {
    session++;
    clearTimeout(timer);
    proposed=null;
    controller.textContent='Speed Limit Controller';
    controller.onclick=()=>controllerState();
    message('Choose a speed option.');
    show('controller','manual');
  }
  async function send(body) {
    const response=await fetch('/ragepilot/cruise',{method:'POST',cache:'no-store',redirect:'error',
      headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
    const data=await response.json();
    if (!response.ok) throw Error(data.error);
    return data;
  }
  async function run(body) {
    const id=++session, started=performance.now();
    clearTimeout(timer);
    if (body.action!=='choices') show();
    if (!body.token && body.action!=='choices') message(body.ticket?'Checking MAX…':'Checking device…');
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
      if (!proposed && body.action==='choices' && dialog.open && !document.hidden) {
        message('Waiting for active cruise and steady driving data…');
        show('refresh','forget');
        timer=setTimeout(()=>run({action:'choices'}),1500);
        return;
      }
      message('Paired. Speed selection requires active Camry cruise and steady driving data.');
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
      speed.oninput=speed.onchange=()=>{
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
  for (const target of document.querySelectorAll('.readout,.hud-speed')) {
    target.style.pointerEvents='auto';
    target.style.cursor='pointer';
    target.setAttribute('role','button');
    target.setAttribute('aria-label','Speed controls');
    target.tabIndex=0;
    target.onclick=()=>document.getElementById('cruise-tile').click();
    target.onkeydown=e=>{
      if (e.key==='Enter' || e.key===' ') {e.preventDefault();target.click();}
    };
  }
  dialog.onclose=()=>{session++;clearTimeout(timer);};
  el('close').onclick=()=>dialog.close();
  el('pair').onclick=()=>run({action:'pair'});
  el('forget').onclick=()=>run({action:'forget'});
  el('refresh').onclick=()=>{show();proposed=null;run({action:'choices'});};
  document.addEventListener('visibilitychange',()=>{if(document.hidden && dialog.open) dialog.close();});
  window.openCruise=(units,requested)=>{
    unit=units;proposed=requested;
    dialog.showModal();
    el('title').textContent='Speed controls';
    if (location.protocol!=='https:' || location.port!=='8443') {
      message('Open the trusted cockpit, then tap Cruise to pair or set MAX.');
      el('secure').href='https://'+location.hostname+':8443/';
      show('secure');return;
    }
    show();
    message('Checking MAX…');
    if (!requested) return menu();
    run({action:'choices'});
  };
})();
