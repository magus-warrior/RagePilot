'use strict';
(() => {
  const el = id => document.getElementById(id);
  const panel = el('hal-panel');
  if (!window.isSecureContext && location.port === '8082') {
    const setup = document.createElement('a');
    setup.href = 'http://' + location.hostname + ':8083/';
    setup.textContent = 'Set up trusted HTTPS for iPhone or Android';
    const https = document.createElement('a');
    https.href = 'https://' + location.hostname + ':8443/hal';
    https.textContent = 'Already set up? Open Hal over HTTPS';
    https.style.cssText = 'display:block;text-align:center;padding:12px 0';
    el('state').after(https);
    setup.style.cssText = 'display:block;text-align:center;padding:12px 0';
    el('state').after(setup);
  }
  const Recognition = window.SpeechRecognition || window.webkitSpeechRecognition;
  const synth = window.speechSynthesis;
  const options = {langs: ['en-US'], processLocally: true};
  let mode = '', mic, pending, timer, restart, generation = 0, sequence = 0, speaking = false;
  const canRecognize = window.isSecureContext && typeof Recognition === 'function';
  const local = canRecognize && 'processLocally' in Recognition.prototype;
  let browserSpeech = false;
  const supported = () => canRecognize && (local || browserSpeech);
  // The cockpit asks once per phone. The switch under Voice options revokes it.
  const speechKey='ragepilot.hal.browser-speech';
  if (panel && canRecognize) { try { browserSpeech=localStorage.getItem(speechKey)==='on'; } catch {} }
  function allowBrowserSpeech() {
    if (!window.confirm('Use this browser’s speech service for voice commands? It may receive audio from each tap. This is remembered on this phone.')) return false;
    el('browser-speech').checked=browserSpeech=true;
    try { localStorage.setItem(speechKey,'on'); } catch {}
    return true;
  }
  if (canRecognize) {
    const choice = document.createElement('label');
    choice.className = 'switch';
    choice.textContent = 'Use browser speech';
    const toggle = document.createElement('input');
    toggle.type = 'checkbox';
    toggle.id = 'browser-speech';
    toggle.autocomplete = 'off';
    toggle.checked = browserSpeech;
    toggle.setAttribute('role','switch');
    toggle.setAttribute('aria-describedby','speech-privacy');
    const note = document.createElement('small');
    note.id = 'speech-privacy';
    note.textContent = panel ? 'Optional. Your browser may send audio from each tap to its speech service.'
      : 'Optional. Your browser may send audio to its speech service, including audio before “Hey Hal” and during replies while hands-free is on.';
    choice.append(toggle);
    if (el('hal-options')) el('hal-options').append(choice, note); else el('state').after(choice, note);
    toggle.onchange = () => {
      browserSpeech = toggle.checked;
      if (panel) { try { localStorage.setItem(speechKey,browserSpeech?'on':'off'); } catch {} }
      stop();
    };
  }
  const wakeVoice = document.createElement('input');
  wakeVoice.type = 'checkbox';
  wakeVoice.autocomplete = 'off';
  wakeVoice.id = 'wake-voice';
  if (document.body.hasAttribute('data-screenless')) {
    try { wakeVoice.checked=localStorage.getItem('ragepilot.hal.spoken')==='on'; } catch {}
  }
  const voiceChoice = document.createElement('label');
  voiceChoice.className = 'switch';
  voiceChoice.textContent = panel ? 'Speak replies' : 'Speak hands-free replies (pauses mic)';
  voiceChoice.append(wakeVoice);
  if (el('hal-options')) el('hal-options').append(voiceChoice); else el('talk').after(voiceChoice);
  const recordings = new Map([
    ['Open driving settings on this phone? Confirm or cancel.', 'settings'],
    ['Open trip diagnostics on this phone? Confirm or cancel.', 'diagnostics'],
    ['Open tools on this phone? Confirm or cancel.', 'tools'],
    ['Device readings are unavailable or out of date.', 'stale']
  ]);
  // Keep microphone diagnostics on the phone.
  let sessions = 0, phrases = 0, commands = 0;
  const counts = document.createElement('small');
  counts.id = 'voice-counts';
  el('talk').after(counts);
  function showCounts() {
    counts.textContent = mode==='wake' ? 'Mic sessions '+sessions+' · Phrases '+phrases+' · Commands '+commands : '';
  }
  const player = new Audio();
  let partialTimer, audioWatch, audioDeadline, listenDeadline, followTimer, followUntil = 0, retries = 0;
  let captureLimit, finishing = false;
  function listeningLabel() {
    if (pending?.warning) return 'Starting in 3 seconds · Say stop or tap STOP WINDOWS';
    if (windowActive) return 'Listening · Say stop or tap STOP WINDOWS';
    if (pending?.window && !pending.ticket) return 'Checking windows…';
    if (pending?.ticket) return 'Tap if clear or say cancel';
    return pending?.drive ? 'Say yes or no' : pending ? 'Say confirm or cancel' : panel ? 'Listening · Say a command'
      : mode !== 'wake' ? 'Listening…'
      : performance.now() < followUntil ? 'Go ahead · Listening for your question'
      : 'Listening for “Hey Hal”';
  }
  function clearFollow() {
    clearTimeout(followTimer);
    followUntil = 0;
  }
  function silence() {
    clearTimeout(audioWatch);
    clearTimeout(audioDeadline);
    player.onended = player.onerror = null;
    player.pause();
    if (synth?.speaking || synth?.pending) synth.cancel();
  }
  let previousAudio;
  function audioMode(type) {
    try {
      const session = navigator.audioSession;
      if (!session) return;
      if (!el('mix').checked || !type) {
        if (previousAudio !== undefined) session.type = previousAudio;
        previousAudio = undefined;
        return;
      }
      if (previousAudio === undefined) previousAudio = session.type;
      session.type = type;
    } catch { /* Hints are optional. Never touch another app's playback. */ }
  }
  el('mix').onchange = () => audioMode(speaking ? 'transient' : mode ? 'ambient' : null);
  function idle() {
    showCounts();
    el('state').textContent = !window.isSecureContext
      ? (location.protocol === 'https:' ? 'This browser does not trust the connection. Check the certificate.'
        : 'HTTP blocks hands-free listening. Open Hal over HTTPS.')
      : !canRecognize ? 'This browser has no speech API. Open in Safari or Chrome, or use keyboard dictation.'
      : browserSpeech ? 'Browser speech selected · Microphone off'
      : local ? 'On-device speech · Microphone off'
      : 'On-device speech unavailable. Turn on Use browser speech below or use keyboard dictation.';
    el('wake').disabled = !canRecognize;
    el('talk').textContent = panel && canRecognize ? 'Tap to talk' : supported() ? 'Talk once' : 'Type or dictate a question';
    el('wake').checked = false;
    el('talk').classList.remove('active');
    document.body.classList.remove('listening');
    audioMode(null);
  }
  function pause() {
    finishing=false;
    clearTimeout(captureLimit);
    clearTimeout(partialTimer);
    clearTimeout(restart);
    clearTimeout(listenDeadline);
    const old = mic;
    mic = null;
    document.body.classList.remove('listening');
    if (old) { try { old.abort(); } catch { /* Already stopped. */ } }
  }
  // Release the recognizer without discarding a question or its answer.
  function endListening(message) {
    generation++;
    mode='';
    pause();
    idle();
    if (message) el('state').textContent=message;
  }
  // Share only the page ID and prompt state with Fleet Manager.
  // A missing dashboard never prevents local cancellation.
  async function mirror(action, data) {
    const res = await fetch('/hal/question', {method:'POST',keepalive:true,
      headers:{'Content-Type':'application/json'},body:JSON.stringify({id:action.id,...data})});
    if (!res.ok) throw Error();
    return res.json();
  }
  async function watch(action, first=true) {
    if (action!==pending || document.hidden || performance.now()>=action.expires) return;
    try {
      const result = await mirror(action,first ? {path:action.path} : {});
      if (action!==pending) {
        if (first) mirror(action,{clear:true}).catch(()=>{});
        return;
      }
      if (!result.active) return;
      if (typeof result.answer==='boolean') return confirm(result.answer);
      action.poll=setTimeout(()=>watch(action,false),350);
    } catch { /* The phone still has its own confirm and cancel buttons. */ }
  }
  function clearQuestion() {
    if (pending?.window) {
      el('yes').textContent='Confirm';
      if (!windowActive) stopButton().hidden=true;
    }
    if (pending?.id) {
      clearTimeout(pending.poll);
      mirror(pending,{clear:true}).catch(()=>{});
    }
    clearTimeout(timer);
    pending = null;
    el('pending').hidden = true;
  }
  function stop() {
    clearFollow();
    sequence++;
    clearQuestion();
    speaking = false;
    silence();
    endListening();
  }
  function resume(delay=250) {
    if (mode!=='wake' || speaking || document.hidden) return;
    if (mic) {
      el('state').textContent = listeningLabel();
      return;
    }
    clearTimeout(restart);
    if (delay===250) el('state').textContent = 'Resuming microphone…';
    restart = setTimeout(listen, delay);
  }
  function reply(text, after, warning=false) {
    // A slow text reply may arrive after the next microphone has started.
    if (!warning && mode==='wake' && !wakeVoice.checked && !speaking) {
      sequence++;
      el('reply').textContent = text;
      if (after) after();
      if (!mic) resume();
      else if (document.body.classList.contains('listening')) el('state').textContent = listeningLabel();
      return;
    }
    // Never play a reply into an open microphone.
    if (mode==='once') endListening(); else pause();
    const id = ++sequence;
    el('reply').textContent = text;
    speaking = false;
    silence();
    let done = false;
    const finish = () => {
      if (done || sequence !== id) return;
      clearTimeout(audioWatch);
      clearTimeout(audioDeadline);
      done = true;
      speaking = false;
      audioMode(mode ? 'ambient' : null);
      if (after) after();
      resume();
    };
    if (!warning && !(panel || mode==='wake' ? wakeVoice : el('spoken')).checked) return finish();
    speaking = true;
    if (mode) el('state').textContent = 'Speaking · wait for the reply to finish';
    if (mode!=='wake') audioMode('transient');
    // Mobile audio engines can lose the completion event during interruptions.
    audioDeadline = setTimeout(() => {
      if (done || sequence !== id) return;
      finish();
      silence();
    }, Math.min(45000, 6000 + text.length * 90));
    // A phone can lose playback focus without emitting ended/error.
    // Ignore callbacks belonging to an earlier reply or a stopped session.
    function watchPlayback(playing) {
      if ((!panel && mode!=='wake') || done || sequence!==id) return;
      clearTimeout(audioWatch);
      const check=()=>{
        if (done || sequence!==id) return;
        if (playing()) audioWatch=setTimeout(check,250);
        else { finish(); silence(); }
      };
      audioWatch=setTimeout(check,1200);
    }
    let attempted = false;
    const localVoice = () => {
      if (sequence !== id || done || attempted) return;
      attempted = true;
      clearTimeout(audioWatch);
      try {
        const voice = synth?.getVoices().find(v => v.localService && /^en/i.test(v.lang));
        if (!voice) return finish();
        const speech = new SpeechSynthesisUtterance(text);
        speech.voice = voice;
        speech.lang = voice.lang;
        speech.onend = speech.onerror = finish;
        synth.speak(speech);
        if (!done && typeof synth.speaking==='boolean') watchPlayback(()=>synth.speaking && !synth.paused);
      } catch { finish(); }
    };
    const clip = recordings.get(text);
    if (!clip) return localVoice();
    player.src = '/static/hal/'+clip+'.mp3';
    player.onended = finish;
    player.onerror = localVoice;
    let position=-1, advanced=performance.now();
    watchPlayback(()=>{
      if (player.currentTime!==position) {position=player.currentTime;advanced=performance.now();}
      return !player.ended && !player.paused && performance.now()-advanced<1200;
    });
    try { player.play()?.catch(localVoice); } catch { localVoice(); }
  }
  async function windowAPI(data) {
    const controller=new AbortController();
    const timeout=setTimeout(()=>controller.abort(),4500);
    try {
      const response=await fetch('/hal/windows',{method:'POST',headers:{'Content-Type':'application/json'},
        body:JSON.stringify(data),cache:'no-store',signal:controller.signal});
      const result=await response.json();
      if (!response.ok) throw Error(result.error || 'Window request failed.');
      return result;
    } finally { clearTimeout(timeout); }
  }
  let windowRun=0, windowActive=false, cancelledOnTap=false;
  function stopButton() {
    let button=el('window-stop');
    if (!button) {
      button=document.createElement('button');
      button.id='window-stop';
      button.textContent='STOP WINDOWS';
      button.style.cssText='position:fixed;bottom:12px;left:12px;background:#a31225;color:white;padding:16px;z-index:2147483647';
      button.onclick=stopWindows;
      document.body.appendChild(button);
    }
    return button;
  }
  async function stopWindows() {
    const waiting=pending?.window;
    clearQuestion();
    if (waiting && !windowActive) return reply('Window request cancelled.');
    const id=++sequence, run=++windowRun;
    try {
      const result=await windowAPI({stop:true});
      if (run!==windowRun) return;
      windowActive=false;
      stopButton().hidden=true;
      if (id===sequence) reply(result.active_job?'Stop requested.':'No active window job.');
    } catch { if (id===sequence) reply('Stop unconfirmed. Check the windows.'); }
  }
  async function moveWindows(ticket) {
    const run=++windowRun;
    windowActive=true;
    stopButton().hidden=false;
    el('reply').textContent='Moving windows. Keep hands clear.';
    if (mic) el('state').textContent=listeningLabel();
    try {
      const {job}=await windowAPI({clear:ticket});
      if (run!==windowRun) return stopWindows();
      for (let i=0; i<180 && run===windowRun; i++) {
        const state=await windowAPI({job});
        if (run!==windowRun) return;
        if (['completed','failed','cancelled'].includes(state.status)) {
          windowActive=false;
          stopButton().hidden=true;
          el('reply').textContent=state.error || 'Window job '+state.status+'.';
          if (mic) el('state').textContent=listeningLabel();
          return;
        }
        await new Promise(resolve=>setTimeout(resolve,550));
      }
      if (run===windowRun) el('reply').textContent='Window status unknown. Tap STOP WINDOWS and check the windows.';
    } catch (error) {
      if (run===windowRun) el('reply').textContent=error.message+' Tap STOP WINDOWS and check the windows.';
    }
  }
  function warnWindows(action) {
    clearTimeout(timer);
    action.warning=true;
    el('pending').hidden=true;
    stopButton().hidden=false;
    const expire=()=>{clearQuestion(); reply('Window request expired.');};
    timer=setTimeout(expire,15000);
    // Stop remains available without reopening a one-shot microphone.
    // A suspended page must never run a delayed window command.
    reply('Moving windows. Keep hands clear. '+action.label,()=>{
      if (pending!==action || document.hidden) return;
      clearTimeout(timer);
      if (mode!=='wake') el('reply').textContent=action.label+' Starting in 3 seconds · Tap STOP WINDOWS to cancel.';
      const until=performance.now()+3000;
      timer=setTimeout(()=>{
        if (pending!==action) return;
        if (document.hidden || performance.now()>until+1000) return expire();
        clearQuestion();
        moveWindows(action.ticket);
      },3000);
    },true);
  }
  async function previewWindows(request,id) {
    const action=pending={window:true,ready:false};
    stopButton().hidden=false;
    try {
      const result=await windowAPI({phrase:request.phrase});
      if (pending!==action) return;
      if (id!==sequence || document.hidden) return clearQuestion();
      if (!result.ticket || !result.label) throw Error('Window request unavailable.');
      action.ticket=result.ticket;
      action.label=result.label;
      if (request.clear || (request.opening && result.label.startsWith('Fully open '))) return warnWindows(action);
      const question=result.label+' No jam protection. Tap if clear or repeat the command with “hands clear.”';
      el('question').textContent=question;
      el('yes').textContent='Clear · Run';
      el('yes').disabled=true;
      el('pending').hidden=false;
      const expire=()=>{clearQuestion(); reply('Window request expired.');};
      timer=setTimeout(expire,20000);
      reply(question,()=>{
        if (pending!==action) return;
        clearTimeout(timer);
        action.ready=true;
        action.expires=performance.now()+8000;
        el('yes').disabled=false;
        timer=setTimeout(expire,8000);
      });
    } catch (error) {
      if (pending===action) { clearQuestion(); reply(error.message); }
    }
  }
  function confirm(yes, tapped=false) {
    if (pending?.window && yes && (!tapped || pending.warning || !pending.ticket)) return;
    const action = pending;
    if (action?.ticket && yes && action.ready && performance.now()<action.expires && !document.hidden)
      return warnWindows(action);
    clearQuestion();
    if (!action || !action.ready || performance.now() >= action.expires || document.hidden)
      return reply('No request is awaiting confirmation.');
    if (!yes) return reply('Cancelled.');
    if (action.drive) return applyPreview(action.drive);
    stop();
    location.assign(action.path);
  }
  // The offline demo owns this state. Never infer a vehicle write from a preview.
  const demo=el('drive-simulation');
  const simulated={limiter:false,profile:'Standard',speed:'48 mph',stock:48,source:'Car',controller:'50 mph'};
  const park=el('demo-park'), roof=el('demo-roof');
  const windows=['front left','front right','rear left','rear right'];
  const positions=new Map(windows.map(name=>[name,'down']));
  let roofPosition='closed';
  function bodyRequest(q) {
    const text=q.replace(/\b(?:sun|moon) roof\b/g,'sunroof').replace(/\bmoonroof\b/g,'sunroof');
    if (!/\b(?:windows?|sunroof)\b/.test(text)) return false;
    if (!demo || !park?.checked) {
      reply(demo?'Select simulated Park first.':'Body controls unavailable by voice.');
      return true;
    }
    const normalized=text.replace(/^(open|close|raise|lower|tilt) (?:the )?(.+)$/,'$2 $1')
      .replace(/^roll (up|down) (?:the )?(.+)$/,'$2 $1').replace(/^(?:roll )?(?:the )?/,'');
    const match=normalized.match(/^(.+) (up|down|open|close|raise|lower|tilt|tilt up|tilt down)$/);
    if (!match) { reply('Name one window, all windows, or the sunroof and an action.'); return true; }
    const [,target,action]=match;
    if (target==='sunroof') {
      const position=({open:'open',close:'closed',tilt:'tilted','tilt up':'tilted','tilt down':'closed'})[action];
      if (!roof.checked || !position) reply('Sunroof or action unavailable.');
      else propose(null,null,{body:{roof:position},question:'Sunroof '+position+'. Clear all hands from the sunroof. Are you ready?'});
      return true;
    }
    const name=target.replace(/ window$/,'');
    const alias=({'driver':'front left','driver s':'front left','left front':'front left','right front':'front right',
      'passenger':'front right','front passenger':'front right','right passenger':'front right',
      'right rear':'rear right','left rear':'rear left','back right':'rear right','back left':'rear left'})[name] || name;
    const targets=target==='all windows'?windows:target.endsWith(' window') && windows.includes(alias)?[alias]:[];
    if (!targets.length || action.startsWith('tilt')) {reply('Specify front or rear and left or right.');return true;}
    const direction=['up','close','raise'].includes(action)?'up':'down';
    const label=targets.length===4?'all four windows':alias+' window';
    const opening=targets.length===4?'all four windows':'the '+label;
    const question='Roll '+opening+' '+direction+'. Clear all hands from '+opening+'. Are you ready?';
    propose(null,null,{body:{targets,direction},question});
    return true;
  }
  function showDemo() {
    el('demo-max').hidden=park.checked;
    el('demo-max').dataset.source=simulated.source;
    el('demo-source').textContent=simulated.source;
    el('demo-value').textContent=simulated.speed;
    el('stock-value').textContent='Car '+simulated.stock+' mph';
    el('wheel-up').disabled=el('wheel-down').disabled=park.checked || simulated.limiter;
    if (park?.checked) {
      demo.textContent='Park · '+[...positions].map(([name,value])=>name+' '+value).join(' · ')+
        (roof.checked?' · Sunroof '+roofPosition:' · No sunroof');
      return;
    }
    demo.textContent='Assist on · MAX '+simulated.speed+' · Limiter '+(simulated.limiter?'on':'off')+' · '+simulated.profile;
  }
  if (demo) {
    showDemo();
    for (const [id,delta] of [['wheel-up',1],['wheel-down',-1]]) el(id).onclick=()=>{
      clearQuestion();
      simulated.stock=Math.max(5,Math.min(90,simulated.stock+delta));
      simulated.speed=simulated.stock+' mph';
      simulated.source='Car';
      showDemo();
      reply('Steering wheel · '+simulated.speed);
    };
    for (const input of [park,roof]) input.onchange=()=>{
      clearQuestion();
      if (park.checked && !simulated.limiter) {
        simulated.source='Car';
        simulated.speed=simulated.stock+' mph';
      }
      showDemo();
      reply('Simulation updated.');
    };
  }
  function preview(command) {
    if (!demo) return panel ? saveSetting(command) : reply('Open the cockpit to change settings by voice. No change made.');
    if (park.checked) return reply('Select simulated Drive for driving commands.');
    if (command.speed && simulated.limiter)
      return propose(null,null,{limiter:false,next:command,question:'Speed Limit Controller is on. Turn it off first?'});
    const question=command.speed?'Set cruise to '+command.speed+'?':command.profile?'Set driving to '+command.profile+'?':
      command.limiter?'Turn on Speed Limit Controller with saved offsets?':'Turn off Speed Limit Controller?';
    return propose(null,null,{...command,question});
  }
  // Uses the same checks and saved preferences as a tap in Settings.
  async function saveSetting({profile,limiter,steering}) {
    const [key,value,label]=profile?['personality',{Aggressive:'0',Standard:'1',Relaxed:'2'}[profile],profile+' driving']:
      steering?['steering_mode',steering,({apex:'Apex',carrot:'CarrotPilot',solo:'Solo'})[steering]+' steering']:
      ['speed_limit_controller',limiter,'Speed Limit Controller '+(limiter?'on':'off')];
    const id=++sequence, controller=new AbortController(), timeout=setTimeout(()=>controller.abort(),4000);
    el('reply').textContent='Setting '+label+'…';
    try {
      const response=await fetch('/ragepilot/controls',{method:'POST',cache:'no-store',signal:controller.signal,
        headers:{'Content-Type':'application/json'},body:JSON.stringify({[key]:value})});
      const state=await response.json();
      if (id!==sequence) return;
      if (!response.ok) return reply(state.error || 'No change made.');
      if (state.queued?.[key]===value) return reply(label+' when you cancel cruise.');
      if (state.values?.[key]!==value) return reply('Change not confirmed. Check Settings.');
      reply(label+(steering?' saved. It switches when cruise MAIN is off.':'.'));
    } catch { if (id===sequence) reply('Change not confirmed. Check Settings.'); }
    finally { clearTimeout(timeout); }
  }
  async function setCruise(unit,speed) {
    const id=++sequence;
    el('reply').textContent='Setting '+speed+' '+unit+'…';
    const result=await window.setCruise(unit,speed,()=>id===sequence && !document.hidden);
    if (id!==sequence || document.hidden) return;
    if (result) return reply(result);
    el('hal-close').click();
    window.openCruise(unit,speed);
  }
  function applyPreview(command) {
    if (!demo || (command.speed && simulated.limiter)) return reply('No change made.');
    if (command.body) {
      if (!park.checked || (command.body.roof && !roof.checked)) return reply('Cancelled.');
      if (command.body.roof) roofPosition=command.body.roof;
      else for (const target of command.body.targets) positions.set(target,command.body.direction);
      showDemo();
      return reply('Simulation updated.');
    }
    if (park.checked) return reply('Cancelled.');
    if (command.speed) {
      simulated.speed=command.speed;
      simulated.source='Voice';
    } else if (command.profile) simulated.profile=command.profile;
    else if (simulated.limiter!==command.limiter) {
      simulated.limiter=command.limiter;
      simulated.source=command.limiter?'Controller':'Hold';
      if (command.limiter) simulated.speed=simulated.controller;
    }
    showDemo();
    if (command.next) return preview(command.next);
    reply('Simulation · '+demo.textContent);
  }
  function propose(label, path, drive) {
    const question = drive?.question || 'Open '+label+' on this phone?';
    const action = pending = {path, drive, ready:false};
    el('yes').textContent=drive?'Yes':'Confirm';
    el('no').textContent=drive?'No':'Cancel';
    el('question').textContent = question;
    el('pending').hidden = false;
    el('yes').disabled = true;
    timer = setTimeout(() => { clearQuestion(); reply('Request expired.'); }, 20000);
    reply(question+(drive?' Yes or no?':' Confirm or cancel.'), () => {
      if (pending !== action) return;
      clearTimeout(timer);
      action.ready = true;
      action.expires = performance.now()+8000;
      el('yes').disabled = false;
      // getRandomValues also works on the device's LAN HTTP address.
      if (!drive && window.crypto?.getRandomValues) {
        const bytes = window.crypto.getRandomValues(new Uint8Array(16));
        action.id = Array.from(bytes, b => b.toString(16).padStart(2,'0')).join('');
        watch(action);
      }
      timer = setTimeout(() => { clearQuestion(); reply('Request expired.'); }, 8000);
    });
  }
  const wake = /^hey hall?(?: |$)/;
  // Keep signs, decimal points, units and negations intact. This cleanup is
  // for requests only. Approvals and speed-limit answers use the original words.
  function requestText(raw) {
    return raw.toLowerCase().trim().replace(/’/g,"'").replace(/[.!?]+$/,'')
      .replace(/,\s+/g,' ').replace(/\b(?:uh+|um+|erm+|please|kindly)\b/g,' ')
      .replace(/\s+/g,' ').trim()
      .replace(/^((?:hey hall? )?)(?:can|could|would|will) you /,'$1')
      .replace(/(?: for me)?(?: thank you| thanks)$/,'').replace(/ for me$/,'')
      .replace(/\b(the|my|set|cruise|speed|to|check|show|open|close|lower|raise|roll|window|windows)(?: \1)+\b/g,'$1');
  }
  const windowNumbers = new Map([
    ['1','driver'], ['one','driver'], ['2','passenger'], ['two','passenger'],
    ['3','rear driver'], ['three','rear driver'], ['4','rear passenger'], ['four','rear passenger']
  ]);
  // Use one existing group ticket. Never split a pair into separate jobs or
  // interpret an unsupported combination as a request for all windows.
  function numberedWindows(match,verb,first,second) {
    const a=windowNumbers.get(first), b=windowNumbers.get(second);
    if (!a) return match;
    if (!second) return verb+' '+a+' window';
    if (!b || a===b) return match;
    const front=new Set(['driver','passenger']);
    if (front.has(a)!==front.has(b)) return match;
    return verb+(front.has(a)?' front windows':' rear windows');
  }
  // Match the entire request. Do not discard an unknown target, a conflicting
  // direction or an amount and accidentally turn it into a full movement.
  function windowRequest(text) {
    if (text.length>120) return;
    const clear=/^hands (?:are )?clear | hands (?:are )?clear$/.test(text);
    const phrase=text.replace(/^hands (?:are )?clear | hands (?:are )?clear$/g,'')
      .replace(/\b(?:the|my) /g,'')
      .replace(/\b(?:driver|passenger)(?:'s| s|s)\b/g,word=>word.startsWith('p')?'passenger':'driver')
      .replace(/\b(?:drive her|diver|dryer)(?= (?:side |site )?window\b)/g,'driver')
      .replace(/\b(driver|passenger|left|right)[ -](?:side|site)\b/g,'$1')
      .replace(/\b(?:win dow|widow)\b/g,'window').replace(/\bback\b/g,'rear')
      .replace(/\b(driver|passenger|front|rear|left|right)(?: \1)+\b/g,'$1')
      .replace(/^(?:role|put) /,'roll ').replace(/^roll (up|down) /,'$1 ')
      .replace(/^(?:roll )?(.+?) (up|down)(?= |$)/,'$2 $1')
      .replace(/^down (?:lower|open) /,'down ').replace(/^up (?:raise|close) /,'up ')
      .replace(/\s*&\s*/g,' and ')
      .replace(/^(\w+) windows? (?:numbers? )?#?(\w+)(?: and (?:window )?(?:number )?#?(\w+))?(?= |$)(?! (?:hundred )?percent$)/,numberedWindows)
      .replace(/^(\w+) all (?:four|4) windows\b/,'$1 all windows')
      .replace(/^(lower|open|raise|close|up|down) both (front|rear) windows\b/,'$1 $2 windows')
      .replace(/^(lower|open|raise|close|up|down) windows\b/,'$1 all windows');
    const match=phrase.match(/^(lower|open|down|raise|close|up) ((?:all|front|rear) windows|(?:(?:front|rear) )?(?:driver|passenger|left|right)(?: (?:front|rear))?(?: window)?|all|front|rear)(?: (?:to )?(.+))?$/);
    if (!match) return;
    const [,verb,target,amount]=match;
    if (amount && !/^(?:half(?: ?way)?|all way|full|fully|(?:\d{1,3}|[a-z]+(?:[ -][a-z]+)?)(?:%| percent))$/.test(amount)) return;
    const down=['lower','open','down'].includes(verb);
    // The device checks the exact amount and interprets percentages. A partial
    // move closes first, even for "lower halfway".
    const full=!amount || /^(?:all way|full|fully|100%|100 percent|one hundred percent)$/.test(amount);
    return {phrase:(down?'lower ':'raise ')+target+(amount?' '+amount:''),clear,opening:down && full};
  }
  // Only a complete, final phrase reaches this point. The device limits each change.
  function cruiseRequest(raw) {
    const phrase = raw.replace(wake,'');
    const match = phrase.match(/^set (?:(?:the|my) )?(?:cruise(?: control)?(?: speed)?|speed|max)(?: to| at)? (.+)$/);
    if (!match) return null;
    const parts = match[1].match(/^(.+?)(?: *(mph|miles (?:per|an) hour|km\/h|kmh|kph|kilomet(?:er|re)s (?:per|an) hour))?$/);
    const unit = parts[2] ? (/^m/.test(parts[2]) ? 'mph' : 'km/h') : document.body.dataset.cruiseUnits;
    const number = parts[1].trim();
    const small = 'zero one two three four five six seven eight nine ten eleven twelve thirteen fourteen fifteen sixteen seventeen eighteen nineteen'.split(' ');
    const tens = 'zero ten twenty thirty forty fifty sixty seventy eighty ninety'.split(' ');
    function belowHundred(text) {
      if (small.includes(text)) return small.indexOf(text);
      const [first,last,...extra]=text.split(/[ -]/);
      const ten=tens.indexOf(first), one=last===undefined?0:small.indexOf(last);
      if (ten<2 || extra.length || one<0 || one>9 || (last!==undefined && !one)) return -1;
      return ten*10+one;
    }
    const hundred=number.match(/^one hundred(?: (?:and )?(.+))?$/);
    let speed=/^\d{1,3}$/.test(number)?Number(number):belowHundred(number);
    if (hundred) {
      const rest=hundred[1] ? belowHundred(hundred[1]) : 0;
      speed=rest<0?-1:100+rest;
    }
    if (speed < 0) return 'Say one whole cruise speed and its units. No change made.';
    if (!['mph','km/h'].includes(unit)) return 'Specify miles per hour or kilometers per hour. No change made.';
    const kph = unit==='mph' ? speed*1.609344 : speed;
    if (kph<8 || kph>145) return 'That speed is outside the cruise range. No change made.';
    if (demo) return {speed:speed+' '+unit};
    if (location.protocol==='https:' && location.port==='8443' && window.openCruise) {
      if (el('max-dialog')?.open) return 'Close the current cruise review first.';
      if (panel && window.setCruise) return {direct:[unit,speed]};
      if (panel) el('hal-close').click();
      window.openCruise(unit,speed);
      return 'I heard '+speed+' '+unit+'. Review cruise MAX and tap Set to confirm.';
    }
    return 'I heard '+speed+' '+unit+'. Cruise is unchanged. Use the steering wheel controls.';
  }
  // Only read-only questions may use interim recognition.
  function reading(text) {
    let words=text.toLowerCase().replace(/[^a-z]+/g,' ').trim();
    if (/\b(windows?|widow|lower|raise|roll|close|hands)\b/.test(words)) return;
    if (!el('hal-orb') && !/^hey hall? /.test(words)) return;
    words=words.replace(/^(?:(?:hey|hi|okay) (?:hall?|how|al|hell|hail)|hall?) /,'').replace(/^please | please$/g,'');
    if (/^(?:what is |what s |check |tell me )?(?:the |my )?cruise(?: control)? (?:speed|target|max|set to)$/.test(words)) return 'cruise target';
    if (/\b(limiter|limit controller|offsets?)\b/.test(words)) return;
    if (/\b(open|set|change|confirm|cancel|cruise|steer|brake|stop|start|reboot)\b/.test(words)) return;
    if (words==='how hot is it') return 'temperature';
    if (words==='are you recording' || words==='is it recording') return 'recording';
    if (!/^(?:hey |what |which |how |much |check |tell |show |list |give |is |can |do |the |my |device |cpu |current |selected |free |available |model|memory|ram\b|temp|storage|space|status|recording)/.test(words)) return;
    const topic=words.match(/\b(memory|ram|temp|temperature|storage|space|status|models?|recording)\b/)?.[1];
    return ({ram:'memory',temp:'temperature',space:'storage'})[topic] || topic;
  }
  function missed(text) {
    if (!el('hal-orb')) return;
    el('heard').textContent='Heard “'+text.slice(0,100)+'”';
    el('reply').textContent=pending?.drive ? 'Say yes or no.' : pending ? 'Say confirm or cancel.' :
      'Try “check memory” or “lower driver window.” Say “Hey Hal” to open a page.';
  }
  window.halLimitPrompt=(question,ready)=>{
    if (mode!=='wake' || pending || speaking || document.hidden) return false;
    reply(question,ready);
    return true;
  };
  async function ask(raw, voice=false) {
    const literal=raw.toLowerCase().replace(/[^a-z0-9 ]/g,' ').replace(/ +/g,' ').trim();
    const phrase=requestText(raw);
    let q=phrase.replace(/[^a-z0-9 ]/g,' ').replace(/ +/g,' ').trim();
    const command=phrase.replace(wake,'').replace(/^(?:hey|hi|okay) (?:al|how|hell|hail|hall?) /,'');
    if (!demo && (pending?.window || windowActive || (voice && cancelledOnTap)) &&
        /^(?:cancel|stop|stop (?:all |the )?windows?|no|never mind|nevermind)$/.test(command)) {
      if (!pending && !windowActive) return reply('Window request cancelled.');
      return stopWindows();
    }
    const mentionsWindow=/\b(?:windows?|widow|win dow)\b/.test(command);
    if (pending?.window && command!=='stop listening') {
      if (pending.warning) return stopWindows();
      const newRequest=panel && voice && (/^set /.test(command) || reading(phrase));
      if (!mentionsWindow && !newRequest) {
        el('reply').textContent=pending.ticket ? 'Tap only if hands are clear, or say cancel.' : 'Checking windows…';
        return;
      }
      clearQuestion();
    }
    if (!pending && !speaking && window.answerLimitReview?.(literal)) {
      el('heard').textContent=raw;
      el('reply').textContent='Checking speed limit response…';
      if (mode==='wake') resume();
      return;
    }
    const body=!demo && (mentionsWindow || /^(?:lower|raise|roll|hands clear)\b|^(?:open|close) (?:the )?(?:passenger|driver|front|rear)\b/.test(command));
    if (voice && !pending && !body && el('hal-orb')) {
      const topic=reading(phrase);
      if (topic) q='hey hal '+topic;
    }
    if (pending) q=literal;
    if (pending?.drive && /^(?:hey hall? )?(yes|no)$/.test(q)) q=q.endsWith('yes')?'confirm':'cancel';
    if (voice && mode==='wake' && pending && !wake.test(q) && !['confirm','cancel','stop listening'].includes(q)) return missed(raw);
    if (voice && mode==='wake' && !pending) {
      if (!wake.test(q) && performance.now() >= followUntil) {
        el('state').textContent='Speech received · No matching command';
        missed(raw);
        return;
      }
      if (wake.test(q) && !q.replace(wake,'')) {
        clearFollow();
        followUntil = performance.now()+7000;
        el('heard').textContent = raw;
        if (el('hal-orb')) el('reply').textContent='Go ahead · What would you like to check?';
        el('state').textContent = listeningLabel();
        followTimer = setTimeout(() => {
          clearFollow();
          if (mic && document.body.classList.contains('listening')) el('state').textContent = listeningLabel();
        }, 7000);
        return;
      }
    }
    clearFollow();
    if (voice) {
      commands++;
      showCounts();
      if (mode==='wake') el('state').textContent='Checking request…';
    }
    q = q.replace(wake,'');
    el('heard').textContent = raw;
    if (q==='stop listening') return stop();
    if (!demo && /^stop (?:all |the )?windows?$/.test(q)) return stopWindows();
    if (pending && q==='cancel') { clearQuestion(); return reply('Cancelled.'); }
    if (pending && q==='confirm') return confirm(true);
    clearQuestion();
    const id = ++sequence;
    if (speaking) { speaking=false; silence(); audioMode(mode ? 'ambient' : null); }
    if (body) {
      const request=voice && panel && !mentionsWindow && !wake.test(phrase) ? null : windowRequest(command);
      if (!request) return reply('Try “window one down”, “raise windows one and two” or “all windows down”.');
      if (windowActive) return reply('Windows already moving. Tap STOP WINDOWS to stop them.');
      return previewWindows(request,id);
    }
    if (/^(?:(?:what is|what s|check|tell me) )?(?:the |my )?cruise(?: control)? (?:speed|target|max|set to)$/.test(q)) {
      const targets=!demo && window.readCruiseTargets?.();
      if (targets) return reply('Car set speed '+targets.stock+' '+targets.unit+'. Openpilot MAX '+targets.max+' '+targets.unit+'.');
      const target=demo?simulated.speed:window.readCruiseTarget?.();
      return reply(target ? 'Displayed cruise target '+target+'.' : 'No fresh cruise target available.');
    }
    if (bodyRequest(q)) return;
    const profile=q.match(/^(?:set|switch|change) (?:the |my )?(?:driving|drive|following)(?: mode| profile| personality)? (?:to )?(standard|relax|relaxed|aggressive)$/);
    if (profile) return preview({profile:({standard:'Standard',relax:'Relaxed',relaxed:'Relaxed',aggressive:'Aggressive'})[profile[1]]});
    const steering=q.match(/^(?:set|switch|change)(?: the)? steering(?: mode)?(?: to)? (apex|carrot|carrot ?pilot|solo)$/);
    if (steering) return preview({steering:steering[1].startsWith('carrot')?'carrot':steering[1]});
    const change=q.match(/^(?:turn|switch) (on|off) (?:the )?speed (?:limiter|limit controller)( with (?:my |the |saved |existing )?offsets?)?$/) ||
      q.match(/^(?:the )?speed (?:limiter|limit controller) (on|off)( with (?:my |the |saved |existing )?offsets?)?$/);
    if (change && !(change[1]==='off' && change[2])) return preview({limiter:change[1]==='on'});
    if (/^(?:is (?:the )?speed (?:limiter|limit controller) (?:on|enabled)|speed (?:limiter|limit controller) status)$/.test(q) && demo)
      return reply('Simulated speed controller is '+(simulated.limiter?'on.':'off.'));
    if (/\b(limiter|offsets?)\b/.test(q)) return reply('Say Hey Hal, turn on speed limiter with offset. No change made.');
    const cruise = cruiseRequest(panel ? command : phrase);
    if (cruise?.direct) return setCruise(...cruise.direct);
    if (cruise) return typeof cruise==='string'?reply(cruise):preview(cruise);
    if (demo) return reply('Try setting cruise, the speed limiter or the driving profile.');
    if (q==='speed limiter status' || q==='is speed limiter on') q='speed controller status';
    if (document.body.hasAttribute('data-wifi') && /^(open|show) /.test(q)) {
      if (/^(open|show) (the )?(driving )?(controls|settings|model|models)$/.test(q)) {
        el('hal-close').click();
        location.hash='controls';
        if (/models?$/.test(q)) el('model-tile').click();
        return;
      }
      return reply('Try “open controls” or “open models”.');
    }
    if (/^(open|show) (the )?(driving )?settings$/.test(q)) return propose('driving settings','/tools#driving-settings');
    if (/^(open|show) (trip )?diagnostics$/.test(q)) return propose('trip diagnostics','/diagnostics');
    if (/^(open|show) tools$/.test(q)) return propose('tools','/tools');
    if (/\b(cruise|speed|accelerate|brake|steer|engage)\b/.test(q) && !/^(is (the )?speed (limit )?controller (on|enabled)|speed controller status)$/.test(q))
      return reply('No change made. Use the vehicle controls for cruise speed. While parked, find Speed Limit Controller under Controls, Gas and Brake.');
    if (!q || q==='help') return reply('Ask about models, temperature, memory or storage. Say open diagnostics to view trip data.');
    if (!/\b(model|models|temperature|hot|memory|storage|space|status|speed|recording)\b/.test(q))
      return reply('I did not recognize that request. No change made.');
    const controller = new AbortController();
    const timeout = setTimeout(() => controller.abort(), 4000);
    try {
      const res = await fetch('/hal/status',{cache:'no-store',signal:controller.signal});
      if (!res.ok) throw Error();
      const s = await res.json();
      if (sequence!==id || document.hidden) return;
      if (q.includes('speed')) return reply(s.speed_limit===null ? 'No speed controller preference is saved.' :
        'The saved speed limit controller preference is '+(s.speed_limit?'on':'off')+'. This does not indicate active control.');
      if (q.includes('models')) return reply(s.models.length ? 'Installed models include '+s.models.join(', ')+'.' : 'No installed models reported.');
      if (q.includes('model')) return reply(s.selected ? 'The selected model is '+s.selected+'.' : 'No model selection available.');
      if (!s.fresh) return reply('Device readings are unavailable or out of date.');
      if (q.includes('recording')) return reply(s.recording ? 'Trip diagnostics are recording.' : 'Trip diagnostics are not recording.');
      const parts = [];
      if (s.temp!=null) parts.push('CPU temperature '+Math.round(s.temp)+' degrees Celsius');
      if (s.memory!=null) parts.push('Memory use '+Math.round(s.memory)+' percent');
      if (s.free!=null) parts.push('Free storage '+Math.round(s.free)+' percent');
      reply(parts.length ? parts.join('. ')+'.' : 'No readings available.');
    } catch { if (sequence===id) reply('I cannot reach RagePilot. No changes made.'); }
    finally { clearTimeout(timeout); }
  }
  function listen() {
    if (!mode || speaking || document.hidden || mic) return;
    let r;
    try {
      r = mic = new Recognition();
      r.lang='en-US';
      if (!browserSpeech) {
        r.processLocally=true;
        if (r.processLocally!==true) throw Error();
      }
      r.interimResults=true;
      // Each tap or explicit hands-free turn uses a fresh recognizer.
      r.continuous=false;
    } catch { stop(); el('state').textContent='Cannot initialize speech recognition in this browser.'; return; }
    const started = performance.now();
    // Recognition can start without reacquiring the microphone after playback.
    const reportsCapture = 'onaudiostart' in r;
    let audioEnded = false, capturing = false, firstResult, interim = '';
    function noFinal() {
      // A phone can end with only an interim transcript. Only answer readings.
      const query=!pending && reading(interim);
      if (query) {
        finishPhrase('Hey Hal '+query);
        el('heard').textContent=interim.slice(0,100);
        return;
      }
      endListening(interim ? 'Incomplete command · Mic off · Tap to try again' : 'No speech heard · Mic off · Tap to try again');
    }
    function deadline(ms, reason) {
      clearTimeout(listenDeadline);
      listenDeadline = setTimeout(() => {
        if (mic!==r) return;
        if (mode==='once' && !reason) return noFinal();
        if (mode==='wake' && !reason) {
          pause();
          retries=0;
          return resume();
        }
        interrupted(reason || 'timeout');
      },ms);
    }
    function interrupted(reason) {
      if (mic!==r) return;
      pause();
      if (mode==='wake' && ++retries<=3) {
        el('state').textContent = 'Reconnecting microphone ('+reason+') · '+retries+'/3';
        return resume(500 * 2**(retries-1));
      }
      stop();
      el('state').textContent = 'Listening stopped ('+reason+'). Check your connection and tap to retry.';
    }
    function captured() {
      if (mic!==r || audioEnded || capturing) return;
      capturing = true;
      sessions++;
      showCounts();
      document.body.classList.add('listening');
      el('state').textContent = listeningLabel();
      deadline(mode==='once' ? 5000 : 15000);
    }
    r.onaudiostart = captured;
    r.onsoundstart = () => {
      if (mic!==r || audioEnded) return;
      captured();
      el('state').textContent='Sound detected…';
      if (mode==='wake') deadline(5000);
    };
    r.onspeechstart = () => {
      if (mic!==r || audioEnded) return;
      clearTimeout(partialTimer);
      captured();
      el('state').textContent='Speech detected…';
      if (mode==='wake') deadline(5000); else clearTimeout(listenDeadline);
    };
    r.onstart = () => {
      if (mic!==r || audioEnded || capturing) return;
      if (!reportsCapture) {
        if (!panel) return captured();
        el('state').textContent='Speech service ready · Waiting for sound';
        deadline(5000);
        return;
      }
      el('state').textContent = 'Waiting for microphone audio…';
      deadline(4000,'no microphone audio');
    };
    // Retire before dispatch. abort() may fire end synchronously, or the browser
    // may omit both end events. Either way this recognizer can answer only once.
    function finishPhrase(text) {
      if (mic!==r || speaking || document.hidden) return;
      if (mode==='once') endListening(); else pause();
      retries=0;
      phrases++;
      showCounts();
      ask(text,true);
      if (mode==='wake') resume();
    }
    // Stop collecting audio but let the browser deliver its final transcript.
    // Another tap can immediately supersede this result, even if end is lost.
    function finishAudio(requestStop) {
      if (mic!==r || audioEnded) return;
      audioEnded=true;
      document.body.classList.remove('listening');
      el('state').textContent='Finishing recognition…';
      if (mode==='wake') return deadline(1500);
      finishing=true;
      clearTimeout(partialTimer);
      el('talk').classList.remove('active');
      el('talk').textContent='Tap to talk';
      deadline(2500);
      if (requestStop) {
        try { r.stop(); } catch { /* A final result may already be on its way. */ }
      }
    }
    r.onspeechend = () => {
      if (mic!==r || audioEnded) return;
      if (mode==='once') finishAudio(true); else deadline(1500);
    };
    r.onresult = e => {
      if (mic!==r || speaking || document.hidden) return;
      captured();
      retries=0;
      clearTimeout(partialTimer);
      // A final prefix plus an interim suffix is still an incomplete command.
      firstResult ??= e.resultIndex || 0;
      const parts=Array.from(e.results).slice(firstResult);
      const text=parts.map(result=>result[0]?.transcript).join(' ').trim();
      if (text && parts.every(result=>result.isFinal)) return finishPhrase(text);
      // Cancel locally even if the browser never finalizes a spoken stop.
      if ((pending?.warning || windowActive) && /\b(stop|cancel|no|wait|abort)\b/i.test(text)) return finishPhrase('cancel');
      if (!audioEnded) el('state').textContent='Speech detected…';
      el('heard').textContent=text.slice(0,100);
      if (mode==='once') {
        interim=text;
        if (!audioEnded) {
          clearTimeout(listenDeadline);
          partialTimer=setTimeout(()=>finishAudio(true),1800);
        }
        return;
      }
      if (!audioEnded) deadline(5000);
      // A stalled interim may answer a read-only question, never an action.
      const query=!pending && reading(text);
      if (query) partialTimer=setTimeout(()=>{
        if (!pending) finishPhrase('Hey Hal '+query);
      },950);
    };
    // Some phones release audio capture without ever delivering onend.
    // Allow time for a final transcript before replacing that session.
    r.onaudioend = () => finishAudio(false);
    r.onnomatch = () => {
      if (mic!==r) return;
      if (mode==='once') return endListening('No match · Mic off · Tap to try again');
      pause();
      resume();
    };
    r.onend = () => {
      if (mic!==r) return;
      if (mode==='once') return noFinal();
      if (!speaking && !audioEnded && performance.now()-started<500) return interrupted('ended early');
      clearTimeout(partialTimer);
      clearTimeout(listenDeadline);
      mic=null;
      retries=0;
      document.body.classList.remove('listening');
      resume();
    };
    r.onerror = e => {
      if (mic!==r) return;
      if (e.error==='no-speech' && mode==='wake' && performance.now()-started>=500) {
        pause();
        retries=0;
        return resume();
      }
      if (['network','aborted','no-speech','audio-capture'].includes(e.error) && mode==='wake') return interrupted(e.error);
      stop();
      const errors = {
        'no-speech':'No speech heard · Mic off · Tap to try again',
        'not-allowed':'Microphone blocked. Allow microphone access for this site and browser in phone settings.',
        'service-not-allowed':'Speech recognition blocked. Check browser and phone speech permissions.',
        'audio-capture':'Microphone unavailable. Close other recording apps and try again.',
        'language-not-supported': browserSpeech ? 'English recognition unavailable in this browser.' : 'Local English unavailable. Try Use browser speech.',
        'network':'Speech service unreachable. Check your phone’s internet connection.'
      };
      el('state').textContent=errors[e.error] || 'Listening stopped ('+e.error+'). Tap to retry.';
    };
    try {
      audioMode('ambient');
      el('heard').textContent='';
      el('state').textContent='Starting microphone…';
      deadline(6000,'timeout');
      r.start();
    } catch (err) {
      if (err.name==='InvalidStateError') return interrupted('microphone busy');
      stop();
      el('state').textContent='Could not start recognition. Check microphone access.';
    }
  }
  async function start(next) {
    if (document.hidden) return;
    if (finishing) endListening();
    if (mode) return stop();
    const id=++generation;
    retries=0;
    mode=next;
    sessions=phrases=commands=0;
    showCounts();
    // Invalidate outstanding requests from a previous Talk once session.
    sequence++;
    if (speaking) { speaking=false; silence(); }
    if (next==='once') {
      // Bound the entire tap, even if setup hangs or noise keeps arriving.
      captureLimit=setTimeout(()=>{
        if (id===generation) endListening('Listening timed out · Mic off · Tap to try again');
      },15000);
    }
    el('talk').textContent='Stop listening';
    el('talk').classList.add('active');
    el('wake').checked=next==='wake';
    el('wake').disabled=next==='once';
    try {
      if (!browserSpeech && Recognition.available) {
        el('state').textContent='Checking on-device speech…';
        const state=await Recognition.available(options);
        if (id!==generation) return;
        if (state==='downloadable' && Recognition.install && window.confirm('Download the English speech pack to this phone?')) {
          if (!await Recognition.install(options)) throw Error();
        } else if (state!=='available') throw Error();
        if (id!==generation) return;
      }
      if (generation===id) listen();
    } catch {
      if (generation===id) {
        stop();
        if (panel && next==='once' && !browserSpeech && allowBrowserSpeech()) return start('once');
        if (el('hal-options')) el('hal-options').open=true;
        el('state').textContent='Local English unavailable. Turn on Use browser speech and tap to talk.';
      }
    }
  }
  el('spoken').parentElement.firstChild.textContent = 'Speak replies outside hands-free';
  el('words').setAttribute('enterkeyhint','send');
  function keyboard() {
    el('words').focus();
    el('state').textContent = 'Type or tap the microphone on your keyboard, then tap Send.';
  }
  el('talk').onclick=()=>supported() ? start('once') : keyboard();
  wakeVoice.onchange=()=>{
    try { localStorage.setItem('ragepilot.hal.spoken',wakeVoice.checked?'on':'off'); } catch {}
    if (mode!=='wake' || speaking || !mic) return;
    pause();
    resume();
  };
  el('wake').onchange=()=>{
    if (panel || !canRecognize || !el('wake').checked) return stop();
    if (!supported()) {
      if (!window.confirm('Use browser speech for hands-free listening? Your browser may send audio to its speech service, including conversations before “Hey Hal”.')) return stop();
      el('browser-speech').checked = browserSpeech = true;
    }
    start('wake');
  };
  el('yes').onclick=()=>confirm(true,true);
  el('no').onclick=()=>{ clearQuestion(); reply('Cancelled.'); };
  el('ask').onsubmit=e=>{
    e.preventDefault();
    if (mode==='once') endListening();
    ask(el('words').value);
    el('words').value='';
  };
  document.querySelectorAll('[data-ask]').forEach(b=>b.onclick=()=>ask(b.dataset.ask));
  document.addEventListener('visibilitychange',()=>{ if (document.hidden) stop(); });
  window.addEventListener('pagehide',stop);
  idle();
  if (panel) {
    const trigger = el('hal');
    const roadVoice = el('road-voice');
    if (roadVoice) roadVoice.onclick=()=>trigger.click();
    trigger.setAttribute('aria-controls',panel.id);
    trigger.setAttribute('aria-expanded','false');
    // Run this separately from recognition. Never record or transmit samples.
    const test=el('hal-test'), meter=el('hal-level');
    let probe;
    function endTest() {
      if (!probe) return;
      const p=probe;
      probe=null;
      clearTimeout(p.timer);
      cancelAnimationFrame(p.frame);
      p.stream?.getTracks().forEach(track=>track.stop());
      p.context?.close().catch(()=>{});
      meter.hidden=true;
      test.disabled=false;
    }
    test.onclick=async()=>{
      stop();
      test.disabled=true;
      const p=probe={};
      const status=el('state');
      status.textContent='Waiting for microphone permission…';
      try {
        p.context=new (window.AudioContext || window.webkitAudioContext)();
        const ready=p.context.resume().catch(()=>{});
        const stream=await navigator.mediaDevices.getUserMedia({audio:true});
        if (probe!==p) { stream.getTracks().forEach(track=>track.stop()); return; }
        p.stream=stream;
        p.timer=setTimeout(()=>{
          if (probe!==p) return;
          status.textContent=p.context.state!=='running' ? 'Audio test paused by browser' :
            p.sound ? 'Mic picked up sound · Tap to talk' : 'No sound detected · Check microphone input';
          endTest();
        },5000);
        await ready;
        if (probe!==p) return;
        const analyser=p.context.createAnalyser();
        analyser.fftSize=1024;
        p.context.createMediaStreamSource(stream).connect(analyser);
        const samples=new Float32Array(analyser.fftSize);
        status.textContent='Say something · Testing microphone only';
        meter.hidden=false;
        function measure() {
          if (probe!==p) return;
          analyser.getFloatTimeDomainData(samples);
          const rms=Math.sqrt(samples.reduce((sum,x)=>sum+x*x,0)/samples.length);
          meter.value=Math.min(1,rms*12);
          if (rms>0.005) p.sound=true;
          p.frame=requestAnimationFrame(measure);
        }
        measure();
      } catch (error) {
        if (probe!==p) return;
        status.textContent='Microphone test failed · '+error.name;
        endTest();
      }
    };
    function closePanel() {
      if (panel.hidden) return;
      endTest();
      stop();
      panel.hidden=true;
      el('heard').textContent='';
      trigger.setAttribute('aria-expanded','false');
      trigger.focus({preventScroll:true});
    }
    function begin() {
      endTest();
      if (!canRecognize) { idle(); return keyboard(); }
      if (!supported()) {
        if (!allowBrowserSpeech()) return stop();
      }
      // A new tap cancels a countdown or a preview still waiting for a ticket.
      cancelledOnTap=pending?.window && (pending.warning || !pending.ready);
      if (cancelledOnTap) {
        clearQuestion();
        el('reply').textContent='Window request cancelled.';
      }
      start('once');
    }
    trigger.onclick=e=>{
      e.preventDefault();
      if (!panel.hidden) return mode && !finishing ? closePanel() : begin();
      panel.hidden=false;
      panel.scrollTop=0;
      el('heard').textContent='';
      el('reply').textContent='Try “set speed to 50”, “set driving to relaxed” or “windows 1 and 2 down”.';
      trigger.setAttribute('aria-expanded','true');
      begin();
    };
    el('talk').onclick=begin;
    el('hal-close').onclick=closePanel;
    document.addEventListener('visibilitychange',()=>{if (document.hidden) closePanel();});
    window.addEventListener('pagehide',closePanel);
  }
})();
