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
  const canSelectMode=(state,h)=>state?.steering_preference && h?.fresh && h.onroad===true;
  const canSave=(state,h)=>state?.writable && h?.fresh && h.onroad===false;
  const queuedNote='Saved for when you disengage. Nothing else to tap.';
  $('controls-display').onclick=()=>$('road-options').click();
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
  function renderMaxSource(h) {
    // A transcript or a difference between stock and MAX does not establish ownership.
    const voice=Boolean(h?.fresh && h.onroad && h.manager && h.started && h.cockpit?.longitudinal &&
      h.cruise_targets?.source==='voice' && Number.isFinite(h.cruise_targets.max_kph) &&
      Math.abs(h.cruise_targets.max_kph-h.cockpit.cruise*3.6)<.15);
    for (const id of ['road-max','cruise-tile']) {
      const button=$(id);
      button.classList.toggle('voice-max',voice);
      if (voice) button.setAttribute('aria-description','Temporary voice MAX');
      else button.removeAttribute('aria-description');
    }
  }
  let apexExpiry, apexUntil=0;
  function renderSteering(h,d) {
    clearTimeout(apexExpiry);
    const scene=$('road').closest('.scene');
    function show(state,label) {
      scene.dataset.apex=state;
      set('road',label);
    }
    function stale() {
      show('stale','Steering status stale');
      window.roadHud?.updateSource?.();
    }
    if (!h?.fresh) return show('off','No live data');
    if (h.observer) return show('off',!h.manager || h.ignition==null?'Waiting for Panda':h.started?'Dashcam · Controls off':h.ignition?'Ignition · Waiting':'Offroad · Web');
    if (h.screenless && !h.manager) return show('off','Offroad · Web');
    if (!h.onroad) return show('off','Offroad');
    if (!d) return show('off','Waiting for telemetry');
    if (d.lateral===false) return show('off','Manual steering');
    if (d.lateral!==true) return show('off','Steering unavailable');
    // An expired controller snapshot has no mode, even if lateral is still on.
    if (!d.mode || (d.mode==='apex' && typeof d.apex_active!=='boolean')) return stale();
    if (d.mode==='apex' && d.apex_active) {
      const remaining=apexUntil-performance.now();
      if (remaining<=0) return stale();
      apexExpiry=setTimeout(stale,Math.ceil(remaining));
      const acquiring=Number.isFinite(d.apex_weight) && d.apex_weight<1;
      return acquiring?show('acquiring','Apex '+Math.floor(d.apex_weight*100)+'%'):show('active',d.apex_side?'Apex · '+d.apex_side+' line':'Apex active');
    }
    if (d.steering_source==='model') return show('off','Model steering');
    const name=['pulse','solo'].includes(d.mode)?d.mode[0].toUpperCase()+d.mode.slice(1):'Lateral';
    show('off',name+' active');
  }
  function render(h) {
    renderMaxSource(h);
    window.showLimitReview?.(h?.fresh && h.onroad && h.manager && h.started && !document.hidden ? h.limit_review : null);
    const ok=!!h?.fresh, d=ok && h.onroad ? h.cockpit : null;
    $('link').dataset.ok=String(ok);
    set('link',ok?'Connected':h?'Stale data':'Offline');
    renderSteering(h,d);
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
    set('record',!ok?'No live data':h.screenless && !h.manager?'Recorder off':h.error?'Recorder error':h.recording?'Recording':h.recording_enabled?'Recorder ready':'Recording off');
    set('assist',!ok?'Waiting for fresh device readings.':h.observer?(h.stopped?.length?'Stopped · '+h.stopped.join(', '):h.alert || (h.started?'Passive · Manual driving':'Passive · Ignition monitor')):h.screenless && !h.manager?'AGNOS '+h.agnos+' · Screenless · Vehicle controls off':(h.onroad?'Onroad':'Offroad')+' · '+modelName(h.model)+' · '+(h.samples||0)+' samples · Last minute');
    graph(ok?h:null);
    if (settings) set('lock',settings.live?'':canSave(settings,h)?'Offroad · editable':canSelectMode(settings,h)?'Steering preference':canStage(settings,h)?'Cruise off · next start':'Read only');
    for (const b of $('switches').querySelectorAll('button')) b.disabled=settings?.live?false:writing || !(canSave(settings,h) || (canSelectMode(settings,h) && b.dataset.key==='steering_mode') || (canStage(settings,h) && b.dataset.key==='speed_limit_controller'));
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
  // Mirror CarControl.HUDControl.AudibleAlert only while receiving live telemetry.
  function alertAudio(button) {
    if (!button) return () => {};
    let context, previous=0, next=0;
    const playing=new Set();
    function stop() {
      previous=0;
      for (const tone of playing) tone.stop();
      playing.clear();
    }
    const speaker=$('speaker'), volume=$('alert-volume');
    const key='ragepilot.alerts.v1';
    let wanted=false, linked=false, lossTimer;
    try {
      const saved=JSON.parse(localStorage.getItem(key));
      wanted=saved?.enabled===true;
      if (Number.isInteger(saved?.level)) volume.value=saved.level;
    } catch {}
    function save() {
      try { localStorage.setItem(key,JSON.stringify({enabled:wanted,level:Number(volume.value)})); } catch {}
    }
    function status() {
      const active=context?.state==='running';
      speaker.textContent=active?'🔊':wanted?'🔈':'🔇';
      speaker.setAttribute('aria-label',active?'Alert sounds on':wanted?'Tap to resume alert sounds':'Alert sounds off');
      button.textContent=active?'Mute':wanted?'Resume & test':'Enable & test';
      button.setAttribute('aria-pressed',String(active));
      set('audio-status',active?'On · One low chime if live data drops.':wanted?'Audio paused · Tap the speaker to resume.':'Off · Uses this device’s media volume.');
      set('volume-value',volume.value+'%');
    }
    volume.oninput=()=>{save();status();};
    volume.onchange=()=>{if (context?.state==='running') tone(660,0);};
    function reset() {
      clearTimeout(lossTimer);
      linked=false;
      stop();
    }
    function close() {
      reset();
      const old=context;
      context=null;
      if (old) {
        old.onstatechange=null;
        old.close().catch(()=>{});
      }
      status();
    }
    function tone(hz, delay) {
      const start=context.currentTime+delay;
      const wave=context.createOscillator(), gain=context.createGain();
      wave.frequency.value=hz;
      gain.gain.setValueAtTime(0,start);
      gain.gain.linearRampToValueAtTime(.2*Number(volume.value)/100,start+.008);
      gain.gain.exponentialRampToValueAtTime(.0001,start+.15);
      wave.connect(gain).connect(context.destination);
      wave.onended=()=>playing.delete(wave);
      playing.add(wave);
      wave.start(start);
      wave.stop(start+.16);
    }
    function enable(test) {
      wanted=true;
      save();
      try {
        if (!context || context.state==='closed') {
          const Audio=window.AudioContext || window.webkitAudioContext;
          context=new Audio();
          context.onstatechange=()=>{if (context.state!=='running') reset(); status();};
        }
        const current=context;
        status();
        current.resume().then(()=>{
          if (context!==current) return;
          status();
          if (test && current.state==='running') tone(660,0);
        }).catch(()=>{if (context===current) close();});
      } catch { close(); }
    }
    button.onclick=()=>{
      if (context?.state!=='running') return enable(true);
      wanted=false;
      save();
      close();
    };
    speaker.onclick=()=>{
      if (wanted && context?.state!=='running') return enable(true);
      $('display-options').showModal();
    };
    document.addEventListener('visibilitychange',()=>{
      if (document.hidden) reset();
      else if (wanted) enable(false);
    });
    window.addEventListener('online',()=>{if (wanted && !document.hidden) enable(false);});
    status();
    if (wanted) enable(false);
    return h=>{
      if (context?.state!=='running' || document.hidden) return;
      try {
        if (h?.fresh) {
          linked=true;
          clearTimeout(lossTimer);
          lossTimer=setTimeout(()=>{
            if (!linked || document.hidden || context?.state!=='running') return;
            reset();
            tone(380,0);
            tone(250,.19);
          },4000);
        }
        const code=!document.hidden && h?.fresh && h.onroad && h.started && h.manager ? h.sound : 0;
        if (!code) { if (previous) stop(); return; }
        const repeat=code===5 ? .45 : code===4 || code===7 ? 1 : 0;
        if (previous===code && (!repeat || context.currentTime<next)) return;
        stop();
        previous=code;
        next=context.currentTime+repeat;
        const pattern=({1:[520,780],2:[780,520],3:[330,330],4:[880,660],5:[1175,1175,1175],
                        6:[740],7:[740,740],8:[990,740]})[code] || [660];
        pattern.forEach((hz,i)=>tone(hz,i*.13));
      } catch { close(); }
    };
  }
  window.readCruiseTargets=()=>{
    const t=last?.cruise_targets;
    if (!last?.fresh || !last.onroad || !last.manager || !last.started || !t ||
        ![t.stock_kph,t.max_kph].every(n=>Number.isFinite(n) && n>0 && n<=145.01)) return null;
    const factor=metric()?1:1.609344;
    return {stock:Math.round(t.stock_kph/factor), max:Math.round(t.max_kph/factor), unit:metric()?'km/h':'mph'};
  };
  window.readCruiseTarget=()=>{
    const speed=last?.cockpit?.cruise;
    if (!last?.fresh || !last.onroad || !Number.isFinite(speed) || speed<=0) return null;
    return metric()?Math.round(speed*3.6)+' kilometers per hour':Math.round(speed*2.236936)+' miles per hour';
  };
  const playAlert=alertAudio($('alert-audio'));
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
    const age=last?.cockpit?.apex_age_s;
    apexUntil=Number.isFinite(age) && age>=0 ? sent+500-age*1000 : 0;
    if (metric()!==wasMetric) scale();
    clearTimeout(expiry);
    if (last?.onroad) expiry=setTimeout(()=>{last=null;render(null);refreshView();},850);
    playAlert(last);
    render(last);
    busy=false;
    refreshView();
    // Count request and render time toward the Drive cadence. Keep one request
    // in flight and leave the steering deadline anchored to the original send.
    const now=performance.now(), elapsed=now-sent;
    const live=last?.fresh && last.onroad;
    let delay=live?450:1000;
    if (live && view==='drive') {
      const budget=last.cockpit?.apex_active===true?apexUntil-now-elapsed-25:Infinity;
      // Aim for 180 ms between starts, never faster than one per 160 ms.
      delay=Math.max(10,160-elapsed,Math.min(180-elapsed,budget));
    }
    timer=setTimeout(poll,delay);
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
    set('controls-model',last?.fresh?'Model · '+modelName(last.model):'Driving model');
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
      if (catalog.recognized && !catalog.writable) button.disabled=true;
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
  const devicePanel=window.cockpitSettings(save);
  const library=$('library')?window.driveLibrary(metric):null;
  let reading=false, generation=0, lastRead=-Infinity, stats, unlocked;
  function refreshView() {
    if (!['trips','controls'].includes(view) || document.hidden) return;
    if (view==='trips' && library) {
      const available=last?.fresh && last.onroad===false && (!wifi || (last.manager && last.ignition===false && last.started===false));
      if (!!available!==unlocked) {
        unlocked=!!available;
        if (available) library.open();
        else {
          library.close();
          set('library-note',last?.fresh?'Recordings are available offroad.':'Waiting for fresh device status.');
        }
      }
      $('refresh-drives').disabled=!available;
    }
    if (stats) devicePanel.totals(view==='trips'?'drive-totals':'settings-totals',stats,last,metric());
    if (!reading && !writing && performance.now()-lastRead>=900) loadSettings();
  }
  // A health poll can be out of phase with navigation. Schedule the next
  // settings read from the previous read, not the last health response.
  let settingsTimer;
  function showSettings(result) {
    stats=result.totals;
    if (view==='trips') {
      if (stats) devicePanel.totals('drive-totals',stats,last,metric());
      return;
    }
    // Frequent Pi observations must not replace an in-progress settings edit.
    const stable=state=>JSON.stringify({...state,shadow:undefined});
    const same=settings && stable(settings)===stable(result);
    settings=result;
    if (same) {
      devicePanel.shadowStatus?.(settings.shadow);
      return;
    }
    if (stats) devicePanel.totals('settings-totals',stats,last,metric());
    set('saved',settings.notice || (settings.live?(Object.keys(settings.queued || {}).length?queuedNote:'Changes save as you tap.'):settings.queued?.speed_limit_controller!==undefined?queuedNote:settings.staging?
      'Cruise MAIN is off. Queue Speed Limit Controller for offroad.':settings.writable?
      'Saved device settings · Refreshing every second':canSelectMode(settings,last)?'Choose steering mode now. It applies with MAIN off and controls inactive.':'Read only · Edit offroad.'));
    devicePanel.paint(settings);
    render(last);
  }
  async function loadSettings() {
    if (writing || reading) return;
    reading=true;
    lastRead=performance.now();
    clearTimeout(settingsTimer);
    settingsTimer=setTimeout(refreshView,1000);
    const token=generation;
    try {
      await authorize;
      const result=await read('/ragepilot/controls');
      if (token===generation && !writing) showSettings(result);
    } catch(e) {
      if (token!==generation) return;
      stats=null;
      $('settings-totals').replaceChildren();
      $('drive-totals')?.replaceChildren();
      settings=null;
      $('switches').replaceChildren();
      $('shortcuts').replaceChildren();
      set('lock',e.code===403?'Display only':'Offline');
      set('saved',e.code===403?e.message:'Could not read settings. Retrying…');
    } finally {
      reading=false;
      if (token!==generation && !writing) refreshView();
    }
  }
  let nextSave;
  async function save(key,value,name) {
    if (writing) {nextSave=[key,value,name];return;}
    if (!(settings?.live || canSave(settings,last) || (key==='steering_mode' && canSelectMode(settings,last)) || (key==='speed_limit_controller' && canStage(settings,last)))) return;
    const token=++generation;
    writing=true;
    render(last);
    set('saved','Saving '+name+'…');
    try {
      const result=await read('/ragepilot/controls',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({[key]:value})});
      if (token!==generation) return;
      showSettings(result);
      set('saved',result.queued?.[key]!==undefined?queuedNote:result.values[key]===value?(key==='steering_mode'?'Preference saved. Switches with MAIN off and controls inactive.':name+' saved.'):'Value did not match. Check the device.');
    } catch(e) {
      if (token===generation) {
        set('saved',name+' could not be verified. Refreshing…');
        settings=null;
        set('lock','Read only');
      }
    } finally {
      writing=false;
      render(last);
      const next=nextSave;
      nextSave=null;
      if (next && settings) save(...next);
    }
  }
  $('controls-drives').onclick=()=>{location.hash='trips';};
  if ($('secure-drives')) $('secure-drives').href='https://'+address+':8443/#trips';
  function navigate() {
    view=location.hash.slice(1);

    if (!['drive','telemetry','trips','controls','tools'].includes(view)) view='drive';
    document.querySelectorAll('.view').forEach(v=>v.hidden=v.id!==view);
    document.querySelectorAll('nav a').forEach(a=>{
      if(a.hash==='#'+view) a.setAttribute('aria-current','page'); else a.removeAttribute('aria-current');
    });
    generation++;
    unlocked=undefined;
    if (view!=='trips') library?.close();
    if (view!=='controls' && view!=='trips') clearTimeout(settingsTimer);
    if (view==='trips' && $('history')) trips();
    if (view==='controls' || view==='trips') {
      lastRead=-Infinity;
      if (view==='controls') {settings=null;render(last);}
      Promise.resolve(authorize).then(refreshView);
    }
    window.roadView?.navigate(view);
  }
  window.addEventListener('hashchange',navigate);
  document.addEventListener('visibilitychange',()=>{
    clearTimeout(timer);
    if (document.hidden) {generation++;library?.close();}
    else {last=null;render(null);poll();navigate();}
  });
  scale(); navigate(); poll();
})();
