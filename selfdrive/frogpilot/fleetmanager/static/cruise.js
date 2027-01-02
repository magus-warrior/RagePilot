'use strict';
(() => {
  const el=id=>document.getElementById('max-'+id);
  const dialog=el('dialog');
  let session=0, timer, unit, proposed;
  const message=text=>{el('state').textContent=text;};
  function show(...ids) {
    for (const child of dialog.querySelector('.actions').children) child.hidden=!ids.includes(child.id.slice(4));
  }
  function presets(values, current, choose) {
    const group=el('presets');
    group.replaceChildren();
    for (const n of values) {
      const b=document.createElement('button');
      b.textContent=n+' '+unit;
      b.setAttribute('aria-pressed',String(n===current));
      b.onclick=()=>choose(n);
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
  action('back','Back',()=>{proposed=null;menu();});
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
      const writable=state.live || state.writable || state.staging;
      const status='Speed Limit Controller is saved '+(saved?'on':'off')+'. ';
      message(status+(queued!==undefined?'Turns '+(queued?'on':'off')+' when you cancel cruise.':state.live?'Uses saved speed offsets.':
        writable?(state.writable?'Uses saved speed offsets.':'Changes queue for offroad for up to 10 minutes.'):
        state.notice || 'Change this setting offroad'+(screenless?' or queue it with cruise MAIN off.':'.')));
      controller.textContent=queued!==undefined?'Cancel waiting change':(state.live || state.writable?'Turn ':'Queue ')+(next?'on':'off')+' Speed Limit Controller';
      controller.onclick=()=>{if (id===session && dialog.open && !document.hidden) controllerState(next);};
      show(...(writable?['controller']:[]),'back');
    } catch(e) {
      if (id!==session) return;
      message(e.message || 'Could not verify the preference.');
      show('back');
    }
  }
  function menu() {
    controller.textContent='Speed Limit Controller';
    controller.onclick=()=>controllerState();
    run({action:'choices'});
  }
  async function send(body) {
    const response=await fetch('/ragepilot/cruise',{method:'POST',cache:'no-store',redirect:'error',
      headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
    const data=await response.json();
    if (!response.ok) throw Error(data.error);
    return data;
  }
  let offer;
  // A quiet refresh leaves the speeds on screen and tappable.
  async function run(body,quiet=false) {
    const id=quiet?session:++session, started=performance.now();
    clearTimeout(timer);
    if (!quiet) { offer=null; show(); }
    if (!body.token && !quiet) message(body.ticket?'Setting '+body.speed+' '+body.unit+'…':'Checking device…');
    let data;
    try {data=await send(body);}
    catch (e) {
      if (id!==session) return;
      message(e.message || 'Status unknown. Check MAX on the device.');
      show('refresh');
      return;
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
      timer=setTimeout(()=>{if (id===session) dialog.close();},900);
    } else if (!data.available) {
      message('Engage cruise and hold a steady speed to change MAX here.');
      show('refresh','controller',...(screenless?[]:['forget']));
    } else {
      const factor=unit==='mph'?1.609344:1;
      const current=Math.round(data.current/factor);
      const options=choices(data,unit), key=options.join()+'/'+current;
      message((proposed && proposed!==current && !options.includes(proposed)?proposed+' '+unit+' is out of reach. MAX moves up to '+
        (unit==='mph'?'5 mph':'8 km/h')+' at a time, within the posted limit. ':'')+'MAX is '+current+' '+unit+'. Tap a speed to set it.');
      if (offer?.key===key) Object.assign(offer,{ticket:data.ticket,started});
      else {
        const shown=offer={key,ticket:data.ticket,started};
        presets(options,current,n=>{
          if (document.hidden || session!==id) return;
          if (n===current) return dialog.close();
          if (performance.now()-shown.started>=8000) return run({action:'choices'});
          run({ticket:shown.ticket,speed:n,unit});
        });
      }
      show('presets','controller',...(screenless?[]:['forget']));
      // Tickets last eight seconds. Keep the open choices current.
      timer=setTimeout(()=>run({action:'choices'},true),Math.max(0,6500-(performance.now()-started)));
    }
  }
  function choices(data,units) {
    const factor=units==='mph'?1.609344:1, current=Math.round(data.current/factor), values=[];
    for (let n=1;n<=145;n++) {
      const kph=Math.round(n*factor*10)/10;
      if (n===current || (kph>=data.low && kph<=data.high)) values.push(n);
    }
    return values;
  }
  // A complete spoken or typed speed. The device allows one 5 mph step at a
  // time, never above the posted limit. Returns null when a choice is needed.
  window.setCruise=async(units,value,live)=>{
    const started=performance.now();
    let data;
    try { data=await send({action:'choices'}); } catch { return null; }
    if (!live()) return '';
    if (!data.paired || !data.available || !data.ticket || performance.now()-started>4000) return null;
    if (!choices(data,units).includes(value)) return null;
    if (value===Math.round(data.current/(units==='mph'?1.609344:1))) return 'MAX is already '+value+' '+units+'.';
    try {
      const result=await send({ticket:data.ticket,speed:value,unit:units});
      return result.applied?'MAX set to '+value+' '+units+'.':'MAX not confirmed. Check the display.';
    } catch(e) { return e instanceof TypeError?'MAX not confirmed. Check the display.':e.message || 'MAX not confirmed. Check the display.'; }
  };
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
  el('refresh').onclick=()=>{proposed=null;run({action:'choices'});};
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
    menu();
  };
})();
