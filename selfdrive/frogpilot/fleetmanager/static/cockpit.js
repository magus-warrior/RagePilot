'use strict';
(() => {
  const $ = id => document.getElementById(id);
  const set = (id, text) => { if ($(id).textContent !== String(text)) $(id).textContent = text; };
  const fmt = (n, unit='', digits=0) => Number.isFinite(n) ? n.toFixed(digits)+unit : '—';
  const pct = n => fmt(n, '%');
  const names=new Map([['toad-macrostiff','MacroStiff']]);
  const modelName = id => names.get(id) || (id || '—').replace(/^toad-/,'').replaceAll('-',' ');
  let api = '/ragepilot', view, override, last, timer, busy = false, writing = false, settings;
  try { override = localStorage.getItem('ragepilot.units'); } catch {}
  const metric = () => override ? override==='metric' : Boolean(last?.metric);
  const point = (fraction, radius) => {
    const a = (-220 + fraction*260)*Math.PI/180;
    return [radius*Math.cos(a), radius*Math.sin(a)];
  };
  const arc = (value,r) => value > 0 ? 'M'+point(0,r)+' A'+r+' '+r+' 0 '+(value*260>180?1:0)+' 1 '+point(value,r) : '';
  function scale() {
    const max = metric() ? 200 : 120;
    set('unit',metric()?'KM/H':'MPH');
    setUnitLabel();
    $('arc').setAttribute('d',arc(1,131));
    const ticks = [];
    for (let i=0; i<=60; i++) {
      const major = i%(metric()?6:5)===0;
      const v = i/60, [x,y] = point(v,99);
      ticks.push('<path stroke="'+(major?'#cee8ff':'#59769b')+'" stroke-width="'+(major?2:1)+'" d="M'+point(v,125)+' L'+point(v,major?112:119)+'"/>');
      if (i%(metric()?6:10)===0) ticks.push('<text text-anchor="middle" dominant-baseline="middle" font-size="12" font-weight="550" fill="#a7bbd6" x="'+x+'" y="'+y+'">'+Math.round(v*max)+'</text>');
    }
    $('ticks').innerHTML = ticks.join('');
  }
  function setUnitLabel() {
    $('units').querySelector('span').textContent='Display · '+(metric()?'km/h':'mph');
  }
  $('units').onclick = () => {
    override=metric()?'imperial':'metric';
    try {localStorage.setItem('ragepilot.units',override);} catch {}
    scale();
    render(last);
  };
  const wifi=document.body.hasAttribute('data-wifi');
  const authorize=wifi?read('/ragepilot/phone',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'}).catch(()=>null):null;
  const canStage=(state,h)=>state?.staging && h?.cruise_off && h?.fresh;
  const canSave=(state,h)=>state?.writable && h?.fresh && h.onroad===false;
  const queuedNote='Queued for offroad for up to 10 minutes. Rebooting first cancels.';
  $('controls-model').onclick=()=>$('model-tile').click();
  $('controls-max').onclick=$('road-max').onclick=$('cruise-tile').onclick=()=>window.openCruise(metric()?'km/h':'mph');
  const plots = [
    ['CPU temperature','max_cpu_temp_c','°C',100], ['Memory use','memory_percent','%',100],
    ['CPU load','cpu','%',100], ['Model latency','model_ms',' ms',80],
    ['Dropped frames','frame_drop_percent','%',100], ['Free storage','free_space_percent','%',100]
  ];
  const samples = new Map();
  for (const [name,key] of plots) {
    samples.set(key,[]);
    const card=document.createElement('article');
    card.className='plot';
    card.innerHTML='<small>'+name+'</small><b>—</b><svg viewBox="0 0 300 70" preserveAspectRatio="none" aria-hidden="true"><path vector-effect="non-scaling-stroke"/></svg>';
    $('graphs').append(card);
  }
  let plotted=0;
  function graph(h) {
    const at=performance.now();
    if (at-plotted<950 && h) return;
    if (!h || at-plotted>5000) samples.forEach(s=>s.length=0);
    plotted=at;
    const cpu=h?.cpu_percent?.filter(Number.isFinite) || [];
    plots.forEach(([,key,unit,limit],i)=>{
      const value = key==='cpu' && cpu.length ? cpu.reduce((a,b)=>a+b)/cpu.length : h?.[key];
      const card=$('graphs').children[i], points=samples.get(key);
      card.querySelector('b').textContent=fmt(value,unit,1);
      if (Number.isFinite(value)) points.push(value); else points.length=0;
      if (points.length>60) points.shift();
      card.querySelector('path').setAttribute('d',points.map((n,j)=>(j?'L':'M')+(300-5*(points.length-j))+' '+(68-66*Math.min(1,Math.max(0,n/limit)))).join(' '));
    });
  }
  function render(h) {
    const ok=!!h?.fresh, d=ok && h.onroad ? h.cockpit : null;
    const steering = ['apex','pulse','solo'].includes(d?.mode) ? d.mode[0].toUpperCase()+d.mode.slice(1) : 'Lateral';
    $('link').dataset.ok=String(ok);
    set('link',ok?'Connected':h?'Stale data':'Offline');
    set('road',!ok?'No live data':h.observer?(!h.manager || h.ignition==null?'Waiting for Panda':h.started?'Dashcam · Controls off':h.ignition?'Ignition · Waiting':'Offroad · Web'):h.screenless?'Offroad · Web':!h.onroad?'Offroad':!d?'Waiting for telemetry':d.lateral?steering+' active':'Manual steering');
    document.body.dataset.cruiseUnits=metric()?'km/h':'mph';
    const parked=ok && h.onroad===false && (!h.observer || (h.manager && h.ignition===false && h.started===false));
    const active=ok && h.onroad && (!h.observer || (h.manager && h.ignition===true && h.started===true));
    window.roadView?.update(active?d:null,!!active,parked,h,metric());
    document.querySelector('.scene').dataset.running=String(!!d?.lateral);
    const k=metric()?3.6:2.236936, speed=Number.isFinite(d?.speed)?d.speed*k:NaN;
    set('speed',fmt(speed));
    $('fill').setAttribute('d',arc(Math.min(1,speed/(metric()?200:120)),131));
    set('cruise',Number.isFinite(d?.cruise)?fmt(d.cruise*k):'—');
    set('left',Number.isFinite(d?.left)?pct(d.left*100):'—'); set('right',Number.isFinite(d?.right)?pct(d.right*100):'—');
    set('offset',Number.isFinite(d?.offset)?fmt(Math.abs(d.offset)*100,' cm')+(Math.abs(d.offset)<.005?'':d.offset>0?' L':' R'):'—');
    set('steer',fmt(d?.angle,'°',1)); set('gap',Number.isFinite(d?.gap)?fmt(d.gap*(metric()?1:3.28084),metric()?' m':' ft'):'—');
    set('accel',fmt(d?.accel,' m/s²',1));
    updateModel(); recommend(); set('temp',ok?fmt(h.max_cpu_temp_c,'°C'):'—');
    set('memory',ok?pct(h.memory_percent):'—'); storage(h);
    set('record',!ok?'No live data':h.screenless && !h.observer?'Recorder off':h.error?'Recorder error':h.recording?'Recording':h.recording_enabled?'Recorder ready':'Recording off');
    set('assist',!ok?'Waiting for fresh device readings.':h.observer?(h.stopped?.length?'Stopped · '+h.stopped.join(', '):h.alert || (h.started?'Passive · Manual driving':'Passive · Ignition monitor')):h.screenless?'AGNOS '+h.agnos+' · Screenless · Vehicle controls off':(h.onroad?'Onroad':'Offroad')+' · '+modelName(h.model)+' · '+(h.samples||0)+' samples · Last minute');
    graph(ok?h:null);
    if (settings) set('lock',canSave(settings,h)?'Offroad · editable':canStage(settings,h)?'Cruise off · next start':'Read only');
    for (const b of $('switches').querySelectorAll('button')) b.disabled=writing || !(canSave(settings,h) || (canStage(settings,h) && b.dataset.key==='speed_limit_controller'));
  }
  async function read(path, options={}) {
    const timeout = new AbortController(), handle=setTimeout(()=>timeout.abort(),3500);
    try {
      const res=await fetch(path,{cache:'no-store',signal:timeout.signal,...options});
      if (!res.ok) {
        const error=new Error((await res.json().catch(()=>null))?.error || 'Device request failed');
        error.code=res.status;
        throw error;
      }
      return await res.json();
    } finally { clearTimeout(handle); }
  }
  async function get(path) {
    const prefix=api;
    try { return await read(prefix+path); }
    catch (e) {
      if (e.code!==404 || prefix==='/toadpilot') throw e;
      api='/toadpilot'; // Compatibility with Fleet Manager until its next restart.
      return read(api+path);
    }
  }
  async function poll() {
    clearTimeout(timer);
    if (document.hidden || busy) return;
    busy=true;
    const wasMetric=metric();
    const sent=performance.now();
    try {
      last=await get('/health');
      if (last.onroad && performance.now()-sent>650) last=null;
    } catch {last=null;}
    if (metric()!==wasMetric) scale();
    if (wifi && view==='controls' && last?.fresh && settings && !writing) {
      const next=last.onroad?'onroad-'+last.cruise_off:'offroad-'+last.ignition;
      if (settingsPhase && next!==settingsPhase) loadSettings();
      settingsPhase=next;
    }
    clearTimeout(expiry);
    if (last?.onroad) expiry=setTimeout(()=>{last=null;render(null);},850);
    render(last);
    busy=false;
    timer=setTimeout(poll,last?.fresh && last.onroad ? (view==='drive'?180:450) : 1000);
  }
  // Clear frozen gauges even if an in-flight request has not timed out yet.
  let expiry;
  function clock() { set('clock',new Date().toLocaleTimeString([],{hour:'2-digit',minute:'2-digit'})); }
  clock(); setInterval(clock,10000);
  $('expand').hidden=!document.fullscreenEnabled;
  $('expand').onclick=async()=>{
    try {if (document.fullscreenElement) await document.exitFullscreen(); else await document.documentElement.requestFullscreen();}
    catch { $('expand').hidden=true; }
  };
  const address=location.hostname;
  if (address) $('trust').href='http://'+address+':8083/';
  if (address && location.port==='8082') {
    const secure=document.createElement('a');
    secure.href='https://'+address+':8443/hal';
    secure.innerHTML='<svg><use href="#mic"/></svg>Hal over HTTPS';
    $('trust').after(secure);
  }
  function preference(key) {
    try {return localStorage.getItem('ragepilot.'+key)==='1';} catch {return false;}
  }
  function remember(key,value) {
    try {localStorage.setItem('ragepilot.'+key,value?'1':'0');} catch {}
  }
  let gb=preference('gb');
  function storage(h) {
    const bytes=h?.free_space_bytes;
    set('free',!h?.fresh?'—':gb?fmt(Number.isFinite(bytes)?bytes/1e9:null,' GB',1):pct(h.free_space_percent));
    $('free-tile').setAttribute('aria-pressed',String(gb));
  }
  $('free-tile').onclick=()=>{gb=!gb;remember('gb',gb);storage(last);};

  const https=location.protocol==='https:';
  const fleet=https && location.port==='8443'?'http://'+address+':8082':'';
  if (fleet) for (const a of document.querySelectorAll('.tools a[href^="/"]')) a.href=fleet+a.getAttribute('href');
  for (const a of document.querySelectorAll('.tools a[href$="/dashcam"], .tools a[href$="/integrations"]')) a.href="https://"+address+":8443"+a.pathname;
  $('setup-link').href=$('trust').href;
  $('secure-link').href='https://'+address+':8443/';
  $('insecure').hidden=https;
  $('secure').hidden=!https;
  let installed=matchMedia('(display-mode: standalone)').matches || navigator.standalone;
  let dismissed=preference('hideInstall'), promptEvent;
  function recommend() {
    $('install').hidden=!!installed || dismissed || last?.screenless || !last?.fresh || last.onroad!==false;
    $('install-tools').hidden=!!installed;
    $('native-install').hidden=!promptEvent;
  }
  $('install').onclick=$('install-tools').onclick=()=>$('install-info').showModal();
  $('close-install').onclick=()=>$('install-info').close();
  $('dismiss').onclick=()=>{
    dismissed=true;remember('hideInstall',true);recommend();$('install-info').close();
  };
  window.addEventListener('beforeinstallprompt',event=>{
    event.preventDefault();promptEvent=event;recommend();
  });
  $('native-install').onclick=async()=>{
    const event=promptEvent;
    promptEvent=null;recommend();
    try {await event.prompt();} catch {} // Manual steps remain available.
  };
  window.addEventListener('appinstalled',()=>{
    installed=true;recommend();$('install-info').close();
  });
  if (https && !document.body.hasAttribute('data-screenless') && 'serviceWorker' in navigator) navigator.serviceWorker.register('/sw.js').catch(()=>{});

  const picker=$('picker'), rebootPath='/ragepilot/model-reboot';
  let catalog, choice, pending=false, checking=false, retry;
  function updateModel() {
    set('model',pending?'Pending…':modelName(last?.model));
    $('reboot').disabled=checking || !last?.fresh || (!!catalog?.screenless && !catalog.model_reboot && !!last.onroad);
    if (choice) set('gate',last?.fresh && last.reboot_hint || (last?.cruise_off?'Cruise MAIN off':'Waiting for confirmed cruise MAIN off'));
  }
  function panel(message,mode) {
    set('picker-state',message);
    $('catalog').hidden=mode!=='list';
    $('warning').hidden=mode!=='confirm';
    $('back').hidden=$('reboot').hidden=mode!=='confirm' && mode!=='save';
    set('reboot',mode==='save'?'Save model':'Confirm reboot');
    $('cancel-reboot').hidden=mode!=='pending';
    picker.scrollTop=0;
  }
  function listModels(message) {
    choice=null;
    const list=$('catalog');
    list.replaceChildren();
    for (const item of catalog.models.filter(m=>m.installed)) {
      const button=document.createElement('button'), tag=document.createElement('small');
      button.textContent=item.name;
      if (item.id===catalog.selected) {
        button.className='selected';
        button.disabled=!catalog.randomizer;
        tag.textContent='Selected';
      } else tag.textContent=item.generation;
      button.append(tag);
      button.onclick=()=>{
        choice=item.id;
        if (catalog.screenless && !catalog.model_reboot) {
          panel('Save '+item.name+' for the next normal start? This disables model randomization.', 'save');
        } else panel('Reboot with '+item.name+'?', 'confirm');
        updateModel();
        $('back').focus({preventScroll:true});
      };
      list.append(button);
    }
    if (!message && catalog.notice) message=catalog.notice;
    if (catalog.screenless && !catalog.model_reboot && list.childElementCount && !message) message='Choose an installed model for the next normal start.';
    panel(message || (list.childElementCount?'Choose an installed model to review the reboot checks.':'No installed models available.'),'list');
  }
  async function checkReboot(body) {
    if (checking) return;
    clearTimeout(retry);
    checking=true;
    choice=null;
    if (body) panel('Sending request…');
    try {
      const state=await read(rebootPath,body?{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)}:{});
      pending=state.pending;
      if (pending || state.state==='rebooting') {
        const target=state.model?modelName(state.model):'Device reboot';
        panel(target+' · '+state.message,pending && state.model?'pending':null);
      } else if (picker.open) listModels(state.message);
    } catch (error) {
      panel(error.code===400?error.message:'Request status unknown. Reopen Model to check.');
      if (body) pending=true; // Reconcile via GET only. Never retry a write.
    } finally {
      checking=false;
      updateModel();
      if (pending) retry=setTimeout(()=>checkReboot(),1000);
    }
  }
  $('model-tile').onclick=async()=>{
    if (checking) {picker.showModal();return;}
    picker.showModal();
    panel('Reading installed models…');
    clearTimeout(retry);
    checking=true;
    try {
      await authorize;
      catalog=await read('/ragepilot/models');
      for (const item of catalog.models) names.set(item.id,item.name);
    } catch (error) {
      panel(error.code===403?error.message:'Models unavailable. Reopen Model to retry.');
      checking=false;
      if (pending) retry=setTimeout(()=>checkReboot(),1000);
      return;
    }
    checking=false;
    if (catalog.screenless && !catalog.model_reboot) listModels();
    else await checkReboot();
  };
  $('close-picker').onclick=()=>picker.close();
  $('back').onclick=()=>listModels();
  $('reboot').onclick=async()=>{
    if (!choice || !last?.fresh || checking) return;
    if (!catalog.screenless || catalog.model_reboot) return checkReboot({model:choice});
    if (last.onroad && !canStage(catalog,last)) return;
    checking=true;
    updateModel();
    try {
      catalog=await read('/ragepilot/models',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({model:choice})});
      listModels(catalog.selected===choice?'Model saved. No reboot requested.':'Reopen Model to verify the selection.');
    } catch (error) {panel(error.message);}
    finally {checking=false;updateModel();}
  };
  $('cancel-reboot').onclick=()=>checkReboot({cancel:true});

  async function trips() {
    $('history').replaceChildren();
    set('history-state','Loading recorded segments…');
    try {
      const {trips}=await get('/trips');
      set('history-state',trips.length ? 'Completed local segments · newest first':'No completed segments yet.');
      $('history').replaceChildren();
      for (const trip of trips.sort((a,b)=>b.started_at-a.started_at)) {
        const card=document.createElement('article'); card.className='trip';
        const label=document.createElement('b'), detail=document.createElement('span'), download=document.createElement('a');
        label.textContent=new Date(trip.started_at*1000).toLocaleString([],{month:'short',day:'numeric',hour:'2-digit',minute:'2-digit',second:'2-digit'});
        detail.textContent=modelName(trip.model)+' · '+trip.samples+' samples';
        download.href=fleet+api+'/trips/'+encodeURIComponent(trip.id)+'/download'; download.textContent='Download trace ↓';
        card.append(label,detail,download); $('history').append(card);
      }
    } catch {set('history-state','Trip history unavailable. Open Diagnostics to retry.');}
  }
  const fields=[
    ['speed_limit_controller','Speed Limit Controller','Use detected limits for the cruise target.'],
    ['automatic_traffic_mode','Automatic Traffic Mode','Switch to traffic behavior at low speeds.'],
    ['traffic_mode_entry_time','Traffic entry delay','Time before entering traffic mode.',.5,30,.5,'s'],
    ['traffic_mode_max_speed_mph','Traffic speed threshold','Upper speed for automatic traffic mode.',5,60,1,'mph'],
    ['improved_stop_and_go','Stop and go','Use the enhanced stop and go behavior.'],
    ['responsive_takeoff','Responsive takeoff','Respond to a moving lead from a stop.'],
    ['matched_lead_prediction','Lead prediction','Match the lead vehicle across sensors.'],
    ['smart_saturation_warning','Steering warning','Warn when steering reaches its limit.'],
    ['live_steering_delay','Steering delay learning','Estimate steering response during drives.'],
    ['telemetry','Drive recording','Save local driving traces and cockpit readings.']
  ];
  function paintSettings() {
    $('switches').replaceChildren();
    set('lock', settings.writable && last?.fresh && !last.onroad?'Offroad · editable':'Read only');
    const offsets=Object.entries(settings.offsets || {}).map(([key,b])=>[
      key,'Offset · '+b.lower+'–'+b.upper+' '+b.unit,'Added to the posted limit.',-b.limit,b.limit,1,b.unit
    ]);
    for (const [key,name,desc,min,max,step,unit] of [fields[0],...offsets,...fields.slice(1)]) {
      const val=settings.queued?.[key] ?? settings.values[key];
      const row=document.createElement('article'), text=document.createElement('div'), title=document.createElement('b'), note=document.createElement('small');
      title.textContent=name; note.textContent=settings.queued?.[key]!==undefined?'Queued · currently '+(settings.values[key]?'on':'off'):desc;
      text.append(title,note); row.append(text);
      function action(label,v) {
        const b=document.createElement('button');
        b.dataset.key=key; b.textContent=label;
        b.setAttribute('aria-label',name+(unit?' '+label:''));
        b.onclick=()=>save(key,v,name);
        return b;
      }
      if (val==null) {
        row.append('Unavailable');
      } else if (unit) {
        const controls=document.createElement('div');
        controls.className='stepper';
        const n=document.createElement('b'); n.textContent=(key.startsWith('offset_') && val>0?'+':'')+val+' '+unit;
        controls.append(action('−',Math.max(min,val-step)),n,action('+',Math.min(max,val+step))); row.append(controls);
      } else {
        const b=action(val?'On':'Off',!val);
        b.setAttribute('role','switch'); b.setAttribute('aria-checked',String(val)); row.append(b);
      }
      $('switches').append(row);
    }
    render(last);
  }
  let settingsPhase='';
  async function loadSettings() {
    if (writing) return;
    settings=null;
    render(last);
    try {
      await authorize;
      settings=await read('/ragepilot/controls');
      set('saved',settings.notice || (settings.queued?.speed_limit_controller!==undefined?queuedNote:settings.staging?'Cruise MAIN is off. Queue Speed Limit Controller for offroad.':wifi && !settings.writable?'Turn cruise MAIN off to queue Speed Limit Controller. Other changes require offroad mode.':'Saved preferences · changes require offroad mode.'));
    } catch(e) {
      if (e.code===403) {
        $('switches').replaceChildren(); set('lock','Display only');set('saved',e.message);return;
      }
      if (e.code===404) {
        try {
          const [state,hal]=await Promise.all([get(''),read('/hal/status')]);
          settings={values:{...state.config,speed_limit_controller:hal.speed_limit},writable:false};
          set('saved','Restart RagePilot to enable the new controls. Existing settings are available in Tools.');
        } catch { settings=null; }
      } else settings=null;
    }
    if (settings) paintSettings();
    else { $('switches').replaceChildren(); set('lock','Offline'); set('saved','Could not read settings. Reopen Controls to retry.'); }
  }
  async function save(key,value,name) {
    if (writing || !(canSave(settings,last) || (key==='speed_limit_controller' && canStage(settings,last)))) return;
    writing=true; render(last); set('saved','Saving '+name+'…');
    try {
      settings=await read('/ragepilot/controls',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({[key]:value})});
      set('saved',settings.queued?.[key]!==undefined?queuedNote:settings.values[key]===value?name+' saved.':'Value did not match. Check the device.');
    } catch (e) {set('saved',name+' could not be verified. Reopen Controls to refresh.');settings.writable=false;}
    finally { writing=false; paintSettings(); }
  }
  function navigate() {
    view=location.hash.slice(1);
    if (wifi && view==='trips') view='drive';
    if (!['drive','telemetry','trips','controls','tools'].includes(view)) view='drive';
    document.querySelectorAll('.view').forEach(v=>v.hidden=v.id!==view);
    document.querySelectorAll('nav a').forEach(a=>{
      if(a.hash==='#'+view) a.setAttribute('aria-current','page'); else a.removeAttribute('aria-current');
    });
    if (view==='trips') trips();
    window.roadView?.navigate(view);
    if (view==='controls') {settingsPhase='';loadSettings();}
  }
  window.addEventListener('hashchange',navigate);
  document.addEventListener('visibilitychange',()=>{
    clearTimeout(timer);
    if (!document.hidden) {last=null;render(null);poll();navigate();}
  });
  scale(); navigate(); poll();
})();
