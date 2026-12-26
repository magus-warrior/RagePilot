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
    el('state').after(choice, note);
    toggle.onchange = () => {
      browserSpeech = toggle.checked;
      stop();
    };
  }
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
  let audioDeadline, listenDeadline, followTimer, followUntil = 0, retries = 0;
  function listeningLabel() {
    return pending ? 'Say confirm or cancel' : mode !== 'wake' ? 'Listening…'
      : performance.now() < followUntil ? 'Go ahead · Listening for your question' : 'Listening for “Hey Hal”';
  }
  function clearFollow() {
    clearTimeout(followTimer);
    followUntil = 0;
  }
  function silence() {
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
    el('talk').textContent = supported() ? 'Talk once' : 'Type or dictate a question';
    el('wake').checked = false;
    el('talk').classList.remove('active');
    document.body.classList.remove('listening');
    audioMode(null);
  }
  function pause() {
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
      clearTimeout(audioDeadline);
      done = true;
      speaking = false;
      audioMode(mode ? 'ambient' : null);
      if (after) after();
      resume();
    };
    if (!el('spoken').checked) return finish();
    speaking = true;
    if (mode) el('state').textContent = 'Speaking · wait for the reply to finish';
    if (mode!=='wake') audioMode('transient');
    // Mobile audio engines can lose the completion event during interruptions.
    audioDeadline = setTimeout(() => {
      if (done || sequence !== id) return;
      finish();
      silence();
    }, Math.min(45000, 6000 + text.length * 90));
    let attempted = false;
    const localVoice = () => {
      if (sequence !== id || done || attempted) return;
      attempted = true;
      try {
        const voice = synth?.getVoices().find(v => v.localService && /^en/i.test(v.lang));
        if (!voice) return finish();
        const speech = new SpeechSynthesisUtterance(text);
        speech.voice = voice;
        speech.lang = voice.lang;
        speech.onend = speech.onerror = finish;
        synth.speak(speech);
      } catch { finish(); }
    };
    const clip = recordings.get(text);
    if (!clip) return localVoice();
    player.src = '/static/hal/'+clip+'.mp3';
    player.onended = finish;
    player.onerror = localVoice;
    try { player.play()?.catch(localVoice); } catch { localVoice(); }
  }
  function confirm(yes) {
    const action = pending;
    clearQuestion();
    if (!action || !action.ready || performance.now() >= action.expires || document.hidden)
      return reply('No request is awaiting confirmation.');
    if (!yes) return reply('Cancelled.');
    stop();
    location.assign(action.path);
  }
  function propose(label, path) {
    const question = 'Open '+label+' on this phone?';
    const action = pending = {path, ready:false};
    el('question').textContent = question;
    el('pending').hidden = false;
    el('yes').disabled = true;
    timer = setTimeout(() => { clearQuestion(); reply('Request expired.'); }, 20000);
    reply(question+' Confirm or cancel.', () => {
      if (pending !== action) return;
      clearTimeout(timer);
      action.ready = true;
      action.expires = performance.now()+8000;
      el('yes').disabled = false;
      // getRandomValues also works on the device's LAN HTTP address.
      if (window.crypto?.getRandomValues) {
        const bytes = window.crypto.getRandomValues(new Uint8Array(16));
        action.id = Array.from(bytes, b => b.toString(16).padStart(2,'0')).join('');
        watch(action);
      }
      timer = setTimeout(() => { clearQuestion(); reply('Request expired.'); }, 8000);
    });
  }
  // Voice can preselect a value. Only the separate Set button can submit it.
  function cruiseRequest(raw) {
    const phrase = raw.toLowerCase().trim().replace(/^hey hall?[, ]+/, '').replace(/[.!?]$/, '').trim();
    const match = phrase.match(/^set (?:the )?cruise(?: control)?(?: speed)?(?: to| at)? (.+)$/);
    if (!match) return null;
    const parts = match[1].match(/^(.+?)(?: *(mph|miles per hour|km\/h|kph|kilometers per hour))?$/);
    const unit = parts[2] ? (/^m/.test(parts[2]) ? 'mph' : 'km/h') : document.body.dataset.cruiseUnits;
    const number = parts[1].trim();
    const small = 'zero one two three four five six seven eight nine ten eleven twelve thirteen fourteen fifteen sixteen seventeen eighteen nineteen'.split(' ');
    const tens = 'zero ten twenty thirty forty fifty sixty seventy eighty ninety'.split(' ');
    const words = number.split(/[ -]/);
    let speed = /^\d{1,3}$/.test(number) ? Number(number) : small.indexOf(number);
    if (words.length <= 2 && tens.indexOf(words[0]) >= 2) {
      const ones = words.length === 1 ? 0 : small.indexOf(words[1]);
      if (ones >= 0 && ones < 10) speed = 10*tens.indexOf(words[0]) + ones;
    }
    if (speed < 0) return 'Say one whole cruise speed and its units. No change made.';
    if (!['mph','km/h'].includes(unit)) return 'Specify miles per hour or kilometers per hour. No change made.';
    const kph = unit==='mph' ? speed*1.609344 : speed;
    if (kph<8 || kph>145) return 'That speed is outside the cruise range. No change made.';
    if (location.protocol==='https:' && location.port==='8443' && window.openCruise) {
      window.openCruise(unit,speed);
      return 'I heard '+speed+' '+unit+'. Review cruise MAX and tap Set to confirm.';
    }
    return 'I heard '+speed+' '+unit+'. Cruise is unchanged. Use the steering wheel controls.';
  }
  async function ask(raw, voice=false) {
    let q = raw.toLowerCase().replace(/[^a-z0-9 ]/g,' ').replace(/ +/g,' ').trim();
    const wake = /^hey hall?(?: |$)/;
    if (voice && mode==='wake' && pending && !wake.test(q) && !['confirm','cancel','stop listening'].includes(q)) return;
    if (voice && mode==='wake' && !pending) {
      if (!wake.test(q) && performance.now() >= followUntil) return;
      if (wake.test(q) && !q.replace(wake,'')) {
        clearFollow();
        followUntil = performance.now()+7000;
        el('heard').textContent = raw;
        el('state').textContent = listeningLabel();
        followTimer = setTimeout(() => {
          clearFollow();
          if (mic) el('state').textContent = listeningLabel();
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
    if (pending && q==='cancel') { clearQuestion(); return reply('Cancelled.'); }
    if (pending && q==='confirm') return confirm(true);
    clearQuestion();
    const id = ++sequence;
    if (speaking) { speaking=false; silence(); audioMode(mode ? 'ambient' : null); }
    const cruise = cruiseRequest(raw);
    if (cruise) return reply(cruise);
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
      r.interimResults=false;
      r.continuous=false;
    } catch { stop(); el('state').textContent='Cannot initialize speech recognition in this browser.'; return; }
    const started = performance.now();
    let audioEnded = false;
    function deadline(ms) {
      clearTimeout(listenDeadline);
      listenDeadline = setTimeout(() => {
        if (mic!==r) return;
        if (mode==='wake' && ms===90000) {
          pause();
          retries=0;
          return resume();
        }
        interrupted('timeout');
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
    r.onstart = () => {
      if (mic!==r) return;
      sessions++;
      showCounts();
      document.body.classList.add('listening');
      el('state').textContent = listeningLabel();
      deadline(90000);
    };
    r.onresult = e => {
      if (mic!==r) return;
      retries=0;

      const final = [];
      for (let i=e.resultIndex || 0; i<e.results.length; i++) {
        if (e.results[i].isFinal) final.push(e.results[i][0].transcript);
      }
      // Ignore playback echo and previously finalized segments.
      if (!final.length || speaking) return;
      phrases++;
      showCounts();
      // A wake word alone, ignored noise or a slow status request may not
      // produce a reply. Recover if the browser also omits audioend/end.
      if (mode==='wake' && !audioEnded) r.onaudioend();
      ask(final.join(' '),true);
    };
    // Some phones release audio capture without ever delivering onend.
    // Allow time for a final transcript before replacing that session.
    r.onaudioend = () => {
      if (mic!==r || mode!=='wake') return;
      audioEnded = true;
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
      deadline(15000);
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
    if (speaking) { sequence++; speaking=false; silence(); }
    el('talk').textContent='Stop listening';
    el('talk').classList.add('active');
    el('wake').checked=next==='wake';
    el('wake').disabled=next==='once';
    try {
      if (!browserSpeech && Recognition.available) {
        const state=await Recognition.available(options);
        if (id!==generation) return;
        if (state==='downloadable' && Recognition.install && window.confirm('Download the English speech pack to this phone?')) {
          if (!await Recognition.install(options)) throw Error();
        } else if (state!=='available') throw Error();
      }
      if (generation===id) listen();
    } catch {
      if (generation===id) { stop(); el('state').textContent='Local English unavailable. Turn on Use browser speech or use keyboard dictation.'; }
    }
  }
  el('words').setAttribute('enterkeyhint','send');
  function keyboard() {
    el('words').focus();
    el('state').textContent = 'Type or tap the microphone on your keyboard, then tap Send.';
  }
  el('talk').onclick=()=>supported() ? start('once') : keyboard();
  el('wake').onchange=()=>{
    if (!canRecognize || !el('wake').checked) return stop();
    if (!supported()) {
      if (!window.confirm('Use browser speech for hands-free listening? Your browser may send audio to its speech service, including conversations before “Hey Hal”.')) return stop();
      el('browser-speech').checked = browserSpeech = true;
    }
    start('wake');
  };
  el('yes').onclick=()=>confirm(true);
  el('no').onclick=()=>{ clearQuestion(); reply('Cancelled.'); };
  el('ask').onsubmit=e=>{ e.preventDefault(); ask(el('words').value); el('words').value=''; };
  document.querySelectorAll('[data-ask]').forEach(b=>b.onclick=()=>ask(b.dataset.ask));
  document.addEventListener('visibilitychange',()=>{ if (document.hidden) stop(); });
  window.addEventListener('pagehide',stop);
  idle();
})();
