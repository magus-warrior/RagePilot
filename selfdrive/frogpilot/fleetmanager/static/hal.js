'use strict';
(() => {
  const el = id => document.getElementById(id);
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
  if (canRecognize) {
    const choice = document.createElement('label');
    choice.className = 'switch';
    choice.textContent = 'Use browser speech';
    const toggle = document.createElement('input');
    toggle.type = 'checkbox';
    toggle.id = 'browser-speech';
    toggle.autocomplete = 'off';
    toggle.setAttribute('role','switch');
    toggle.setAttribute('aria-describedby','speech-privacy');
    const note = document.createElement('small');
    note.id = 'speech-privacy';
    note.textContent = 'Optional. Your browser may send audio to its speech service, including audio before “Hey Hal” and during replies while hands-free is on.';
    choice.append(toggle);
    if (el('hal-options')) el('hal-options').append(choice, note); else el('state').after(choice, note);
    toggle.onchange = () => {
      browserSpeech = toggle.checked;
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
  voiceChoice.textContent = 'Speak hands-free replies (pauses mic)';
  voiceChoice.append(wakeVoice);
  if (el('hal-options')) el('hal-options').append(voiceChoice); else el('talk').after(voiceChoice);
  const recordings = new Map([
    ['Open driving settings on this phone? Confirm or cancel.', 'settings'],
    ['Open trip diagnostics on this phone? Confirm or cancel.', 'diagnostics'],
    ['Open tools on this phone? Confirm or cancel.', 'tools'],
    ['Device readings are unavailable or out of date.', 'stale']
  ]);
  // Keep diagnostics on the phone. Never send speech or transcripts to the device.
  let sessions = 0, phrases = 0, commands = 0;
  const counts = document.createElement('small');
  counts.id = 'voice-counts';
  el('talk').after(counts);
  function showCounts() {
    counts.textContent = mode==='wake' ? 'Mic sessions '+sessions+' · Phrases '+phrases+' · Commands '+commands : '';
  }
  const player = new Audio();
  let partialTimer, audioWatch, audioDeadline, listenDeadline, followTimer, followUntil = 0, retries = 0;
  function listeningLabel() {
    if (pending?.ticket) return 'Tap if clear or say cancel';
    return pending?.drive ? 'Say yes or no' : pending ? 'Say confirm or cancel' : mode !== 'wake' ? 'Listening…'
      : performance.now() < followUntil ? 'Go ahead · Listening for your question' : 'Listening for “Hey Hal”'+(wakeVoice.checked ? '' : ' · Continuous');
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
    el('talk').textContent = el('hal-orb') ? 'Start listening' : supported() ? 'Talk once' : 'Type or dictate a question';
    el('wake').checked = false;
    el('talk').classList.remove('active');
    document.body.classList.remove('listening');
    audioMode(null);
  }
  function pause() {
    clearTimeout(partialTimer);
    clearTimeout(restart);
    clearTimeout(listenDeadline);
    const old = mic;
    mic = null;
    document.body.classList.remove('listening');
    if (old) { try { old.abort(); } catch { /* Already stopped. */ } }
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
    if (pending?.ticket) el('yes').textContent='Confirm';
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
    generation++;
    sequence++;
    mode = '';
    pause();
    clearQuestion();
    speaking = false;
    silence();
    idle();
  }
  function resume(delay=250) {
    if (!mode || speaking || document.hidden) return;
    if (mic) {
      el('state').textContent = listeningLabel();
      return;
    }
    clearTimeout(restart);
    if (delay===250) el('state').textContent = 'Resuming microphone…';
    restart = setTimeout(listen, delay);
  }
  function reply(text, after) {
    // Keep one capture session across text replies, including confirmations.
    if (mode==='wake' && !wakeVoice.checked && !speaking) {
      sequence++;
      el('reply').textContent = text;
      if (after) after();
      if (!mic) resume();
      else if (document.body.classList.contains('listening')) el('state').textContent = listeningLabel();
      return;
    }
    // Phones can silently lose capture during playback without sending onend.
    // Retire this recognizer before playback and start a fresh one in finish.
    pause();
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
    if (!(mode==='wake' ? wakeVoice : el('spoken')).checked) return finish();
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
      if (mode!=='wake' || done || sequence!==id) return;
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
    const response=await fetch('/hal/windows',{method:'POST',headers:{'Content-Type':'application/json'},
      body:JSON.stringify(data),cache:'no-store',signal:AbortSignal.timeout(4500)});
    const result=await response.json();
    if (!response.ok) throw Error(result.error || 'Window request failed.');
    return result;
  }
  let windowRun=0;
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
    clearQuestion();
    ++sequence;
    ++windowRun;
    try {
      const result=await windowAPI({stop:true});
      stopButton().hidden=true;
      reply(result.active_job?'Stop requested.':'No active window job.');
    } catch { reply('Stop unconfirmed. Check the windows.'); }
  }
  async function moveWindows(ticket) {
    const run=++windowRun;
    stopButton().hidden=false;
    el('reply').textContent='Sending window request…';
    try {
      const {job}=await windowAPI({clear:ticket});
      if (run!==windowRun) return stopWindows();
      for (let i=0; i<180 && run===windowRun; i++) {
        const state=await windowAPI({job});
        if (run!==windowRun) return;
        if (['completed','failed','cancelled'].includes(state.status)) {
          stopButton().hidden=true;
          el('reply').textContent=state.error || 'Window job '+state.status+'.';
          return;
        }
        await new Promise(resolve=>setTimeout(resolve,550));
      }
    } catch (error) {
      if (run===windowRun) el('reply').textContent=error.message+' Check the windows.';
    }
  }
  async function previewWindows(phrase,id) {
    try {
      const result=await windowAPI({phrase});
      if (id!==sequence || document.hidden) return;
      const question=result.label+' No jam protection. Tap only if all openings are clear.';
      const action=pending={ticket:result.ticket,ready:false};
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
    } catch (error) { if (id===sequence) reply(error.message); }
  }
  function confirm(yes, tapped=false) {
    if (pending?.ticket && yes && !tapped) return;
    const action = pending;
    clearQuestion();
    if (!action || !action.ready || performance.now() >= action.expires || document.hidden)
      return reply('No request is awaiting confirmation.');
    if (!yes) return reply('Cancelled.');
    if (action.ticket) return moveWindows(action.ticket);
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
    if (!demo) return reply('Voice changes are unavailable in this cockpit. No change made.');
    if (park.checked) return reply('Select simulated Drive for driving commands.');
    if (command.speed && simulated.limiter)
      return propose(null,null,{limiter:false,next:command,question:'Speed Limit Controller is on. Turn it off first?'});
    const question=command.speed?'Set cruise to '+command.speed+'?':command.profile?'Set driving to '+command.profile+'?':
      command.limiter?'Turn on Speed Limit Controller with saved offsets?':'Turn off Speed Limit Controller?';
    return propose(null,null,{...command,question});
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
  // Voice can preselect a value. Only the separate Set button can submit it.
  function cruiseRequest(raw) {
    const phrase = raw.toLowerCase().trim().replace(/\s+/g,' ').replace(/^hey hall?[, ]+/, '').replace(/[.!?]$/, '').trim();
    const match = phrase.match(/^set (?:the )?(?:cruise(?: control)?(?: speed)?|speed|max)(?: to| at)? (.+)$/);
    if (!match) return null;
    const parts = match[1].match(/^(.+?)(?: *(mph|miles per hour|km\/h|kmh|kph|kilomet(?:er|re)s per hour))?$/);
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
      if (el('hal-panel')) el('hal-close').click();
      window.openCruise(unit,speed);
      return 'I heard '+speed+' '+unit+'. Review cruise MAX and tap Set to confirm.';
    }
    return 'I heard '+speed+' '+unit+'. Cruise is unchanged. Use the steering wheel controls.';
  }
  // Only read-only questions may bypass the wake phrase in the open panel.
  function reading(text) {
    let words=text.toLowerCase().replace(/[^a-z]+/g,' ').trim();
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
      'Try “check memory” or “what model is selected?” For actions, say “Hey Hal” first.';
  }
  window.halLimitPrompt=(question,ready)=>{
    if (mode!=='wake' || pending || speaking || document.hidden) return false;
    reply(question,ready);
    return true;
  };
  async function ask(raw, voice=false) {
    let q = raw.toLowerCase().replace(/[^a-z0-9 ]/g,' ').replace(/ +/g,' ').trim();
    if (!pending && !speaking && window.answerLimitReview?.(q)) {
      el('heard').textContent=raw;
      el('reply').textContent='Checking speed limit response…';
      if (mode==='wake') resume();
      return;
    }
    const wake = /^hey hall?(?: |$)/;
    if (voice && mode==='wake' && !pending && el('hal-orb')) {
      const topic=reading(raw);
      if (topic) q='hey hal '+topic;
    }
    if (pending?.drive && /^(?:hey hall? )?(yes|no)$/.test(q)) q=q.endsWith('yes')?'confirm':'cancel';
    if (voice && mode==='wake' && pending && !wake.test(q) && !['confirm','cancel','stop listening'].includes(q)) return missed(raw);
    if (voice && mode==='wake' && !pending) {
      const direct=el('hal-panel') && /^set (?:the )?(?:cruise|speed|max)\b/.test(q);
      if (!direct && !wake.test(q) && performance.now() >= followUntil) {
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
      if (mode!=='wake') pause();
      commands++;
      showCounts();
      el('state').textContent='Checking request…';
    }
    q = q.replace(wake,'');
    if (voice && mode==='once') { mode=''; idle(); }
    el('heard').textContent = raw;
    if (q==='stop listening') return stop();
    if (!demo && /^stop (?:all )?windows?$/.test(q)) return stopWindows();
    if (pending && q==='cancel') { clearQuestion(); return reply('Cancelled.'); }
    if (pending && q==='confirm') return confirm(true);
    clearQuestion();
    const id = ++sequence;
    if (speaking) { speaking=false; silence(); audioMode(mode ? 'ambient' : null); }
    if (!demo && /^(?:lower|raise|roll)\b|\bwindows?\b|^(?:open|close) (?:the )?(?:passenger|driver|front|rear)\b/.test(q))
      return previewWindows(raw,id);
    if (/^(?:(?:what is|what s|check|tell me) )?(?:the |my )?cruise(?: control)? (?:speed|target|max|set to)$/.test(q)) {
      const targets=!demo && window.readCruiseTargets?.();
      if (targets) return reply('Car set speed '+targets.stock+' '+targets.unit+'. Openpilot MAX '+targets.max+' '+targets.unit+'.');
      const target=demo?simulated.speed:window.readCruiseTarget?.();
      return reply(target ? 'Displayed cruise target '+target+'.' : 'No fresh cruise target available.');
    }
    if (bodyRequest(q)) return;
    const profile=q.match(/^set (?:the )?(?:driving|drive)(?: mode| profile| personality)? (?:to )?(standard|relax|relaxed|aggressive)$/);
    if (profile) return preview({profile:({standard:'Standard',relax:'Relaxed',relaxed:'Relaxed',aggressive:'Aggressive'})[profile[1]]});
    const change=q.match(/^(?:turn|switch) (on|off) (?:the )?speed (?:limiter|limit controller)( with (?:my |the |saved |existing )?offsets?)?$/) ||
      q.match(/^(?:the )?speed (?:limiter|limit controller) (on|off)( with (?:my |the |saved |existing )?offsets?)?$/);
    if (change && !(change[1]==='off' && change[2])) return preview({limiter:change[1]==='on'});
    if (/^(?:is (?:the )?speed (?:limiter|limit controller) (?:on|enabled)|speed (?:limiter|limit controller) status)$/.test(q) && demo)
      return reply('Simulated speed controller is '+(simulated.limiter?'on.':'off.'));
    if (/\b(limiter|offsets?)\b/.test(q)) return reply('Say Hey Hal, turn on speed limiter with offset. No change made.');
    const cruise = cruiseRequest(raw);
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
      // Some phones stop producing results after the first continuous phrase.
      r.continuous=mode==='wake' && !wakeVoice.checked && !document.body.hasAttribute('data-screenless');
    } catch { stop(); el('state').textContent='Cannot initialize speech recognition in this browser.'; return; }
    const started = performance.now();
    // Recognition can start without reacquiring the microphone after playback.
    const reportsCapture = 'onaudiostart' in r;
    let audioEnded = false, capturing = false;
    function deadline(ms) {
      clearTimeout(listenDeadline);
      listenDeadline = setTimeout(() => {
        if (mic!==r) return;
        if (mode==='wake' && ms===90000) {
          pause();
          retries=0;
          return resume();
        }
        if (ms===5000 && mode==='wake') {
          pause();
          return resume();
        }
        interrupted(ms===4000 ? 'no microphone audio' : 'timeout');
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
      deadline(90000);
    }
    r.onaudiostart = captured;
    r.onsoundstart = () => {
      if (mic!==r || audioEnded) return;
      captured();
      el('state').textContent='Sound detected…';
    };
    r.onspeechstart = () => {
      if (mic!==r || audioEnded) return;
      // A new utterance may repeat a query even when the previous final never arrived.
      clearTimeout(partialTimer);
      answered=null;
      captured();
      el('state').textContent='Speech detected…';
      if (mode==='wake') deadline(5000);
    };
    r.onstart = () => {
      if (mic!==r || audioEnded || capturing) return;
      if (!reportsCapture) {
        if (!el('hal-panel')) return captured();
        el('state').textContent='Speech service ready · Waiting for sound';
        deadline(5000);
        return;
      }
      el('state').textContent = 'Waiting for microphone audio…';
      deadline(4000);
    };
    // Some browsers leave a continuous session open with only interim text.
    // Only synthesize a canonical read-only query, never an arbitrary command.
    let answered;
    r.onspeechend = () => {
      if (mic===r && mode==='wake' && !audioEnded && !speaking) deadline(5000);
    };
    r.onresult = e => {
      if (mic!==r) return;
      captured();
      retries=0;

      clearTimeout(partialTimer);
      const final = [], interim = [];
      for (let i=e.resultIndex || 0; i<e.results.length; i++) {
        (e.results[i].isFinal ? final : interim).push(e.results[i][0].transcript);
      }
      // Ignore playback echo and previously finalized segments.
      if (speaking) return;
      if (!final.length) {
        const text=interim.join(' ').trim();
        el('state').textContent='Speech detected…';
        if (text) el('heard').textContent=text.slice(0,100);
        if (mode!=='wake') return;
        if (!audioEnded) deadline(5000);
        if (pending || !text) return;
        const query=reading(text);
        if (query && (query!==answered?.query || answered.index!==(e.resultIndex || 0))) partialTimer=setTimeout(()=>{
          if (mic!==r || pending || speaking || document.hidden) return;
          answered={query,index:e.resultIndex || 0};
          phrases++;
          ask('Hey Hal '+query,true);
          if (el('hal-orb')) el('heard').textContent=text.slice(0,100);
        },950);
        return;
      }
      const previous=answered;
      answered=null;
      el('state').textContent=listeningLabel();
      if (previous && previous.index===(e.resultIndex || 0) && reading(final.join(' '))===previous.query) {
        if (r.continuous && !audioEnded) deadline(90000);
        return;
      }
      phrases++;
      showCounts();
      // A wake word alone, ignored noise or a slow status request may not
      // produce a reply. Recover if the browser also omits audioend/end.
      if (mode==='wake' && !audioEnded) {
        if (r.continuous) deadline(90000);
        else r.onaudioend();
      }
      ask(final.join(' '),true);
      // A final transcript needs no further wait for audioend or end.
      if (mode==='wake' && mic===r && !r.continuous && !speaking && document.body.hasAttribute('data-screenless')) {
        clearTimeout(listenDeadline);
        pause();
        resume();
      }
    };
    // Some phones release audio capture without ever delivering onend.
    // Allow time for a final transcript before replacing that session.
    r.onaudioend = () => {
      if (mic!==r || mode!=='wake') return;
      audioEnded = true;
      document.body.classList.remove('listening');
      el('state').textContent = 'Finishing recognition…';
      clearTimeout(listenDeadline);
      listenDeadline = setTimeout(() => {
        if (mic!==r) return;
        pause();
        resume();
      },1500);
    };
    r.onend = () => {
      if (mic!==r) return;
      if (mode==='wake' && !speaking && !audioEnded && performance.now()-started<500) return interrupted('ended early');
      clearTimeout(partialTimer);
      clearTimeout(listenDeadline);
      mic=null;
      retries=0;
      document.body.classList.remove('listening');
      if (mode==='wake') resume(); else { mode=''; idle(); }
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
      el('state').textContent='Starting microphone…';
      deadline(mode==='wake' ? 6000 : 15000);
      r.start();
    } catch (err) {
      if (err.name==='InvalidStateError') return interrupted('microphone busy');
      stop();
      el('state').textContent='Could not start recognition. Check microphone access.';
    }
  }
  async function start(next) {
    if (mode) return stop();
    const id=++generation;
    retries=0;
    mode=next;
    sessions=phrases=commands=0;
    showCounts();
    // Invalidate outstanding requests from a previous Talk once session.
    sequence++;
    if (speaking) { speaking=false; silence(); }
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
        if (el('hal-options')) el('hal-options').open=true;
        el('state').textContent='Local English unavailable. Turn on Use browser speech and tap Start listening.';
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
    if (!canRecognize || !el('wake').checked) return stop();
    if (!supported()) {
      if (!window.confirm('Use browser speech for hands-free listening? Your browser may send audio to its speech service, including conversations before “Hey Hal”.')) return stop();
      el('browser-speech').checked = browserSpeech = true;
    }
    start('wake');
  };
  el('yes').onclick=()=>confirm(true,true);
  el('no').onclick=()=>{ clearQuestion(); reply('Cancelled.'); };
  el('ask').onsubmit=e=>{ e.preventDefault(); ask(el('words').value); el('words').value=''; };
  document.querySelectorAll('[data-ask]').forEach(b=>b.onclick=()=>ask(b.dataset.ask));
  document.addEventListener('visibilitychange',()=>{ if (document.hidden) stop(); });
  window.addEventListener('pagehide',stop);
  idle();
  const panel = el('hal-panel');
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
            p.sound ? 'Mic picked up sound · Tap Start listening' : 'No sound detected · Check microphone input';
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
      el('wake').checked=true;
      el('wake').onchange();
    }
    trigger.onclick=e=>{
      e.preventDefault();
      if (!panel.hidden) return closePanel();
      panel.hidden=false;
      panel.scrollTop=0;
      el('heard').textContent='';
      el('reply').textContent='Try “set cruise to 50” or “what is my cruise target?”.';
      trigger.setAttribute('aria-expanded','true');
      begin();
    };
    el('talk').onclick=()=>mode ? closePanel() : begin();
    el('hal-close').onclick=closePanel;
    document.addEventListener('visibilitychange',()=>{if (document.hidden) closePanel();});
    window.addEventListener('pagehide',closePanel);
  }
})();
