// Run from the checkout with Node and jsdom 24.
const {JSDOM} = require('jsdom');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const root = 'selfdrive/frogpilot/fleetmanager/';
const html = fs.readFileSync(root+'templates/hal.html','utf8');
const js = fs.readFileSync(root+'static/hal.js','utf8');
const wait = ms => new Promise(resolve=>setTimeout(resolve,ms));
async function httpPhone() {
  const dom = new JSDOM(html,{url:'http://192.0.2.1:8082/hal',runScripts:'outside-only',pretendToBeVisual:true});
  const w=dom.window, el=id=>w.document.getElementById(id);
  w.isSecureContext=false;
  w.Audio=class {pause(){}};
  const messages=[], nav=[];
  w.fetch=async (url,opts)=>{
    assert.equal(url,'/hal/question');
    messages.push(JSON.parse(opts.body));
    return {ok:true,json:async()=>({active:false})};
  };
  w.navigate=path=>nav.push(path);
  w.eval(js.replace('location.assign(action.path)','window.navigate(action.path)'));
  assert.equal(el('wake').disabled,true);
  el('spoken').checked=false;
  el('talk').click();
  assert.equal(w.document.activeElement,el('words'));
  el('words').value='Hey Hal, open settings.';
  el('ask').dispatchEvent(new w.Event('submit',{cancelable:true}));
  assert.equal(el('words').value,'');
  assert.equal(el('pending').hidden,false);
  assert.deepEqual(nav,[]);
  assert.match(messages[0].id,/^[a-f0-9]{32}$/);
  assert.deepEqual(messages[0],{id:messages[0].id,path:'/tools#driving-settings'});
  el('yes').click();
  assert.deepEqual(nav,['/tools#driving-settings']);
  assert.deepEqual(messages[1],{id:messages[0].id,clear:true});
  dom.window.close();
}
async function phoneSpeech(hasLocal) {
  const dom = new JSDOM(html,{url:'https://192.0.2.1:8443/hal',runScripts:'outside-only',pretendToBeVisual:true});
  const w=dom.window, el=id=>w.document.getElementById(id);
  w.isSecureContext=true;
  let active=null;
  w.confirm=()=>false;
  w.webkitSpeechRecognition=class {
    static async available(){return 'unavailable'}
    start(){active=this}
    abort(){active=null}
  };
  if (hasLocal) w.webkitSpeechRecognition.prototype.processLocally=false;
  w.Audio=class {pause(){}};
  w.eval(js);
  el('spoken').checked=false;
  el('wake').click();
  await wait(5);
  assert.equal(active,null);
  assert.equal(el('wake').checked,false);
  assert.match(el('state').textContent,/Use browser speech/);
  el('browser-speech').click();
  assert.equal(active,null);
  assert.equal(el('wake').disabled,false);
  el('wake').click();
  assert.ok(active);
  assert.equal(el('wake').checked,true);
  active.onresult({results:[{isFinal:true,0:{transcript:'Hey Hal open settings'}}]});
  assert.equal(el('pending').hidden,false);
  await wait(300);
  assert.ok(active);
  active.onerror({error:'not-allowed'});
  assert.match(el('state').textContent,/Microphone blocked/);
  assert.equal(el('wake').checked,false);
  el('wake').click();
  el('browser-speech').click();
  assert.equal(active,null);
  assert.equal(el('wake').checked,false);
  if (hasLocal) {
    // A timed-out speech pack check cannot start the microphone later.
    let resolve, expire;
    w.webkitSpeechRecognition.available=()=>new Promise(done=>{resolve=done});
    w.setTimeout=(fn,ms)=>{if (ms===15000) expire=fn};
    el('talk').click();
    assert.match(el('state').textContent,/Checking on-device/);
    assert.equal(active,null);
    expire();
    resolve('available');
    await wait(5);
    assert.match(el('state').textContent,/timed out/);
    assert.equal(active,null);
  } else {
    w.confirm=()=>true;
    el('wake').click();
    assert.equal(el('browser-speech').checked,true);
    assert.ok(active);
    el('wake').click();
    assert.equal(active,null);
  }
  dom.window.close();
}
async function interruptions() {
  const dom = new JSDOM(html,{url:'https://car.test/hal',runScripts:'outside-only',pretendToBeVisual:true});
  const w=dom.window, el=id=>w.document.getElementById(id);
  w.isSecureContext=true;
  let active=null, starts=0, clock=1000, status=0;
  Object.defineProperty(w.performance,'now',{value:()=>clock});
  const tasks=new Map();
  let serial=0;
  w.setTimeout=(fn,ms)=>{tasks.set(++serial,{fn,ms});return serial};
  w.clearTimeout=id=>tasks.delete(id);
  function fire(delay) {
    const entry=[...tasks].find(([,task])=>delay===task.ms);
    assert.ok(entry,'expected timer '+delay);
    tasks.delete(entry[0]);
    clock+=delay;
    entry[1].fn();
  }
  w.SpeechRecognition=class {
    start(){assert.equal(this.continuous,false);starts++;active=this;this.onstart()}
    abort(){active=null;this.onend()}
  };
  w.SpeechRecognition.prototype.processLocally=false;
  w.Audio=class {pause(){}};
  w.SpeechSynthesisUtterance=class {};
  w.speechSynthesis={cancel(){},getVoices:()=>[{lang:'en-US',localService:true}],speak(){}};
  w.fetch=async url=>{
    assert.equal(url,'/hal/status');status++;
    return {ok:true,json:async()=>({selected:'Test'})};
  };
  w.eval(js);
  el('wake-voice').checked=true;
  const say=(...words)=>active.onresult({resultIndex:words.length-1,
    results:words.map(transcript=>({isFinal:true,0:{transcript}}))});
  function rearmed() {
    assert.equal(active,null);
    fire(250);
    assert.ok(active);
    assert.equal(el('heard').textContent,'');
    active.onaudiostart();
  }
  el('wake').click();
  say('background noise');
  rearmed();
  const first=active;
  say('background noise','Hey Hal');
  first.onend();
  rearmed();
  assert.match(el('state').textContent,/Go ahead/);
  clock+=900;
  say('what model is selected');
  await wait(5);
  assert.equal(status,1);
  assert.equal(active,null);
  assert.match(el('reply').textContent,/Test/);
  fire(6000+el('reply').textContent.length*90);
  rearmed();
  assert.equal(starts,4);
  say('hey Hal');
  rearmed();
  fire(7000);
  say('model');
  rearmed();
  clock+=600;
  assert.equal(status,1);
  const stale=active;
  active.onerror({error:'no-speech'});
  fire(250);
  stale.onend();
  assert.ok(active);
  active.onerror({error:'network'});
  fire(500);
  for(let i=0;i<5;i++){fire(15000);rearmed()}
  assert.equal(starts,13);
  active.onaudioend();
  say('background speech');
  rearmed();
  active.onaudioend();
  fire(1500);
  rearmed();
  active.onnomatch();
  rearmed();
  assert.equal(starts,16);
  active.onerror({error:'aborted'});
  el('wake').click();
  assert.equal(tasks.size,0);
  assert.equal(active,null);
  el('wake-voice').checked=false;
  w.SpeechRecognition.prototype.onaudiostart=null;
  el('wake').click();

  const stalled=active;
  assert.match(el('state').textContent,/Waiting for microphone/);
  fire(4000);
  fire(500);
  stalled.onaudiostart();
  assert.match(el('state').textContent,/Waiting for microphone/);
  active.onaudiostart();
  assert.match(el('state').textContent,/Listening for/);
  const retired=active;
  say('Hey Hal model');
  await wait(5);
  assert.equal(status,2);
  rearmed();
  assert.notEqual(active,retired);
  retired.onerror({error:'not-allowed'});
  retired.onaudioend();
  retired.onend();
  say('Hey Hal model','Hey Hal model');
  await wait(5);
  assert.equal(status,3);
  rearmed();
  assert.match(el('state').textContent,/Listening for/);
  el('wake').click();
  assert.equal(active,null);
  el('wake').click();
  active.onaudiostart();
  say('Hey Hal model');
  await wait(5);
  assert.equal(status,4);
  rearmed();
  const partial=transcript=>active.onresult({results:[{isFinal:false,0:{transcript}}]});
  assert.equal(active.interimResults,true);
  partial('check my');
  assert.equal(el('heard').textContent,'check my');
  partial('Hey Hal open settings');
  assert.ok(![...tasks.values()].some(task=>task.ms===950));
  partial('Hey Hal check memory');
  const interim=active;
  fire(950);
  await wait(5);
  assert.equal(status,5);
  rearmed();
  interim.onresult({results:[{isFinal:true,0:{transcript:'Hey Hal check memory.'}}]});
  assert.equal(status,5);
  partial('Hey Hal check temperature');
  fire(950);
  await wait(5);
  assert.equal(status,6);
  rearmed();
  partial('Hey Hal check storage');
  fire(5000);
  fire(250);
  assert.ok(active);
  assert.equal(status,6);
  const orb=w.document.createElement('span');
  orb.id='hal-orb';
  w.document.body.append(orb);
  for (const phrase of ['check memory','Hey Al, what is the temperature?', 'Which model is selected?', 'How much storage is free?']) {
    say(phrase);
    await wait(5);
    rearmed();
  }
  assert.equal(status,10);
  say('open settings');
  assert.equal(el('pending').hidden,true);
  assert.match(el('heard').textContent,/open settings/);
  assert.match(el('reply').textContent,/Hey Hal/);
  rearmed();
  say('set cruise to 50');
  assert.equal(status,10);
  el('wake').click();
  el('wake').click();
  for (const delay of [500,1000,2000]) {
    active.onerror({error:'network'});
    fire(delay);
  }
  active.onerror({error:'network'});
  assert.equal(active,null);
  assert.equal(el('wake').checked,false);
  assert.equal(tasks.size,0);
  dom.window.close();
}
async function repeatCommands() {
  const dom = new JSDOM(html,{url:'https://car.test/hal',runScripts:'outside-only',pretendToBeVisual:true});
  const w=dom.window, el=id=>w.document.getElementById(id);
  w.isSecureContext=true;
  let active, utterance, starts=0, requests=0;
  w.webkitSpeechRecognition=class {
    start(){starts++;active=this;this.onstart()}
    abort(){active=null;this.onend()}
  };
  w.Audio=class {pause(){}};
  w.SpeechSynthesisUtterance=class {};
  w.speechSynthesis={cancel(){},getVoices:()=>[{lang:'en-US',localService:true}],speak(s){utterance=s}};
  w.fetch=async url=>{
    assert.equal(url,'/hal/status');
    requests++;
    return {ok:true,json:async()=>({selected:'Model '+requests})};
  };
  w.eval(js);
  el('wake-voice').checked=true;
  el('browser-speech').click();
  el('wake').click();
  const results=[];
  const say=text=>{
    results.push({isFinal:true,0:{transcript:text}});
    active.onresult({results,resultIndex:results.length-1});
  };
  for(let n=1;n<=5;n++) {
    const retired=active;
    say('Hey Hal, what model is selected?');
    await wait(5);
    assert.equal(el('reply').textContent,'The selected model is Model '+n+'.');
    assert.equal(starts,n);
    assert.equal(active,null);
    retired.onresult({results:[{isFinal:true,0:{transcript:'Hey Hal status'}}]});
    assert.equal(requests,n);
    utterance.onend();
    await wait(300);
    assert.notEqual(active,retired);
    assert.match(el('state').textContent,/Listening for/);
  }
  assert.match(el('voice-counts').textContent,/Mic sessions 6 · Phrases 5 · Commands 5/);
  const old=active;
  say('Hey Hal model');
  await wait(5);
  old.onend();
  utterance.onend();
  await wait(300);
  assert.equal(starts,7);
  say('Hey Hal model');
  await wait(5);
  assert.equal(requests,7);
  utterance.onend();
  await wait(300);
  w.speechSynthesis.getVoices=()=>{throw Error('audio session unavailable')};
  say('Hey Hal model');
  await wait(300);
  assert.equal(requests,8);
  assert.ok(active);
  el('wake').click();
  utterance.onend();
  assert.equal(active,null);
  dom.window.close();
}
async function cockpitVoice(transcript) {
  const panel=fs.readFileSync(root+'templates/hal_overlay.html','utf8');
  const {window:w}=new JSDOM('<body data-cruise-units="mph"><button id="hal"></button><aside id="hal-panel" hidden><button id="hal-close"></button>'+panel+'</aside>',
    {url:'https://phone.test:8443/',runScripts:'outside-only',pretendToBeVisual:true});
  const el=id=>w.document.getElementById(id);
  let mic;
  const requests=[], spoken=[];
  w.isSecureContext=true;
  w.Audio=class {pause(){}};
  w.SpeechRecognition=class {
    start(){mic=this;this.onstart();this.onaudiostart();}
    abort(){mic=null;}
  };
  w.SpeechRecognition.prototype.processLocally=false;
  w.SpeechSynthesisUtterance=class {constructor(text){this.text=text;}};
  w.speechSynthesis={getVoices:()=>[{localService:true,lang:'en-US'}],speak:s=>{spoken.push(s.text);s.onend();}};
  w.openCruise=(...args)=>requests.push(args);
  w.eval(js);
  assert.equal(el('wake-voice').checked,false);
  el('wake-voice').click();
  el('hal').click();
  assert.match(el('state').textContent,/Listening/);
  el('hal').click();
  assert.equal(mic,null);
  el('hal').click();
  const say=isFinal=>mic.onresult({results:[{isFinal,0:{transcript}}]});
  say(false);
  assert.equal(el("heard").textContent,transcript);
  assert.deepEqual(requests,[]);
  say(true);
  assert.deepEqual(requests,[['mph',50]]);
  assert.match(spoken[0],/50 mph.*Set/);
  assert.equal(mic,null);
  assert.equal(el('hal-panel').hidden,true);
  await wait(300);
  assert.equal(mic,null);
  w.close();
}
// The same cockpit mic must accept a new tap while the panel is still open.
async function tapToTalk() {
  const panel=fs.readFileSync(root+'templates/hal_overlay.html','utf8');
  const {window:w}=new JSDOM('<body data-screenless data-wifi><button id="hal"></button><button id="road-voice"></button>'+
    '<aside id="hal-panel" hidden><button id="hal-close"></button>'+panel+'</aside>',
    {url:'https://phone.test:8443/',runScripts:'outside-only',pretendToBeVisual:true});
  const el=id=>w.document.getElementById(id), tasks=new Map();
  let serial=0, mic=null, starts=0, requests=0, consent=false, prompts=0, speech, deferred;
  w.setTimeout=(fn,ms)=>{tasks.set(++serial,{fn,ms});return serial};
  w.clearTimeout=id=>tasks.delete(id);
  function fire(ms) {
    const item=[...tasks].find(([,task])=>task.ms===ms);
    assert.ok(item,'expected timer '+ms);
    tasks.delete(item[0]);
    item[1].fn();
  }
  w.isSecureContext=true;
  w.confirm=()=>{prompts++;return consent};
  w.Audio=class {pause(){}};
  w.SpeechSynthesisUtterance=class {constructor(text){this.text=text}};
  w.speechSynthesis={getVoices:()=>[{localService:true,lang:'en-US'}],
    speak(s){speech=s;this.speaking=true},cancel(){this.speaking=false}};
  w.webkitSpeechRecognition=class {
    start(){
      assert.equal(mic,null);
      assert.equal(this.continuous,false);
      mic=this;
      starts++;
      this.onstart();
    }
    stop(){mic=null} // No automatic final, audioend or end.
    abort(){mic=null;this.onend()} // May end synchronously.
  };
  w.webkitSpeechRecognition.prototype.onaudiostart=null;
  w.fetch=async url=>{
    assert.equal(url,'/hal/status');
    requests++;
    if (deferred) return deferred;
    return {ok:true,json:async()=>({selected:'Test '+requests,fresh:true,memory:42})};
  };
  w.eval(js);
  const flush=()=>new Promise(resolve=>setImmediate(resolve));
  const result=(r,transcript,isFinal=true)=>r.onresult({results:[{isFinal,0:{transcript}}]});
  function tap(id='hal') {
    el(id).click();
    assert.ok(mic,'one tap should start a fresh microphone');
    assert.equal(el('wake').checked,false);
    assert.equal(w.document.body.classList.contains('listening'),false);
    mic.onaudiostart();
    assert.ok(w.document.body.classList.contains('listening'));
    return mic;
  }
  function off() {
    assert.equal(mic,null);
    assert.equal(el('wake').checked,false);
    assert.equal(w.document.body.classList.contains('listening'),false);
    assert.equal(el('talk').classList.contains('active'),false);
    assert.equal(tasks.size,0,'no microphone timers or automatic restart');
  }
  el('hal').click(); // Browser speech requires explicit opt-in on this phone.
  off();
  assert.equal(starts,0);
  consent=true;
  let old;
  for (const id of ['hal','hal','road-voice','road-voice','talk','hal','talk','road-voice']) {
    const current=tap(id);
    if (old) {
      old.onend();
      old.onaudioend();
      old.onerror({error:'not-allowed'});
      result(old,'lower all windows');
      assert.equal(mic,current);
    }
    result(current,'check model');
    await flush();
    off();
    assert.equal(requests,starts);
    assert.match(el('reply').textContent,new RegExp('Test '+requests));
    assert.equal(el('heard').textContent,'check model');
    old=current;
  }
  assert.equal(starts,8);
  assert.equal(prompts,2);
  tap();
  fire(5000);
  off();
  assert.match(el('state').textContent,/no speech/i);
  tap().onspeechstart();
  fire(15000);
  off();
  for (const error of ['aborted','no-speech','audio-capture','network','not-allowed']) {
    tap().onerror({error});
    off();
  }
  tap().onnomatch();
  off();
  el('hal').click();
  fire(4000);
  off();
  const partial=tap();
  result(partial,'check memory',false);
  partial.onend();
  await flush();
  off();
  assert.match(el('reply').textContent,/42 percent/);
  const action=tap();
  result(action,'lower window 1',false);
  action.onspeechend();
  assert.equal(mic,null);
  fire(2500);
  off();
  assert.equal(requests,9,'incomplete actions are never dispatched');
  const stalled=tap();
  result(stalled,'set speed to 50',false);
  fire(1800);
  assert.equal(mic,null);
  const ended=tap();
  result(stalled,'lower driver window');
  ended.onaudioend();
  const fresh=tap('road-voice');
  result(ended,'lower window 2');
  assert.equal(mic,fresh);
  fresh.onaudioend();
  result(fresh,'check model');
  await flush();
  off();
  assert.equal(requests,10);
  // Retapping while an earlier request or spoken reply is still outstanding.
  let resolve;
  deferred=new Promise(done=>{resolve=done});
  result(tap(),'check model');
  deferred=null;
  el('wake-voice').click();
  const next=tap();
  resolve({ok:true,json:async()=>({selected:'Old'})});
  await flush();
  assert.equal(mic,next);
  assert.doesNotMatch(el('reply').textContent,/Old/);
  result(next,'check model');
  await flush();
  assert.equal(mic,null);
  assert.match(speech.text,/Test 12/);
  const again=tap('talk');
  assert.equal(w.speechSynthesis.speaking,false);
  speech.onend();
  assert.equal(mic,again);
  el('talk').click();
  off();
  tap();
  el('hal-close').click();
  off();
  tap();
  Object.defineProperty(w.document,'hidden',{value:true});
  w.document.dispatchEvent(new w.Event('visibilitychange'));
  off();
  assert.equal(el('hal-panel').hidden,true);
  w.close();
}
async function run() {
  await tapToTalk();
  for (const phrase of ['set cruise to fifty','set speed to 50','set MAX to fifty']) await cockpitVoice(phrase);
  await repeatCommands();
  await interruptions();
  await phoneSpeech(false);
  await phoneSpeech(true);
  await httpPhone();
  const dom = new JSDOM(html,{url:'https://car.test/hal',runScripts:'outside-only',pretendToBeVisual:true});
  const w=dom.window, el=id=>w.document.getElementById(id);
  w.isSecureContext = true;
  let active, spoken=[], calls=[], nav=[];
  w.navigator.audioSession={type:'auto'};
  w.SpeechRecognition=class {
    start(){assert.equal(this.processLocally,true);active=this}
    abort(){active=null}
  };
  w.SpeechRecognition.prototype.processLocally=false;
  w.SpeechSynthesisUtterance=class {constructor(t){this.text=t}};
  w.speechSynthesis={cancel(){},getVoices:()=>[{lang:'en-US',localService:true}],speak(s){
    spoken.push(s.text); s.onend();
  }};
  w.Audio=class{play(){this.onended?.();return Promise.resolve()} pause(){}};
  w.fetch=async (url, opts)=>{
    calls.push(url);
    assert.ok(['/hal/status','/hal/question'].includes(url));
    return {ok:true,json:async()=>({selected:'MacroStiff',fresh:false,active:false})};
  };
  w.navigate=path=>nav.push(path);
  w.eval(js.replace('location.assign(action.path)','window.navigate(action.path)'));
  el('wake-voice').checked=true;
  const say=t=>active.onresult({results:[{isFinal:true,0:{transcript:t}}]});
  el('talk').click();
  say('What model is selected?');
  await wait(10);
  assert.equal(spoken.pop(),'The selected model is MacroStiff.');
  assert.equal(active,null);
  assert.equal(w.navigator.audioSession.type,'auto');
  el('wake').click();
  say('open settings');
  await wait(300);
  assert.equal(el('pending').hidden,true);
  w.document.body.dataset.cruiseUnits='mph';
  say('Hey Hal set cruise to 50');
  await wait(300);
  assert.match(el('reply').textContent,/50 mph.*unchanged/);
  assert.equal(el('pending').hidden,true);
  const reviews=[];
  w.openCruise=(...args)=>reviews.push(args);
  say('Hey Hal, set cruise to fifty.');
  assert.deepEqual(reviews,[]); // Not the paired :8443 origin.
  delete w.openCruise;
  assert.match(el('reply').textContent,/50 mph.*unchanged/);
  await wait(300);
  say('Hey Hal set cruise to fifty-five kilometers per hour');
  assert.match(el('reply').textContent,/55 km\/h.*unchanged/);
  for (const invalid of ['-50','5.0','50 or 60','150','0']) {
    await wait(300);
    say('Hey Hal set cruise to '+invalid);
    assert.match(el('reply').textContent,/No change/);
  }
  await wait(300);
  assert.equal(calls.length,1);
  say('Hey Hal open diagnostics');
  await wait(300);
  assert.equal(el('pending').hidden,false);
  say('cancel');
  await wait(300);
  assert.equal(nav.length,0);
  say('Hey Hal open settings');
  await wait(300);
  say('confirm');
  assert.deepEqual(nav,['/tools#driving-settings']);
  assert.equal(active,null);
  el('wake').click();
  say('Hey Hal open tools');
  await wait(300);
  Object.defineProperty(w.document,'hidden',{value:true});
  w.document.dispatchEvent(new w.Event('visibilitychange'));
  assert.equal(active,null);
  assert.equal(el('pending').hidden,true);
  assert.equal(el('wake').checked,false);
  dom.window.close();
  console.log('Hal browser tests passed');
}
run().catch(e=>{console.error(e);process.exit(1)});
