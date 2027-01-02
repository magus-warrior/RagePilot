// Simulated speech and window service only. No vehicle or browser audio access.
const {JSDOM}=require('jsdom');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const read=name=>fs.readFileSync('selfdrive/frogpilot/fleetmanager/'+name,'utf8');
const html='<body data-screenless data-wifi><button id="hal"></button><aside id="hal-panel" hidden><button id="hal-close"></button>'+
  read('templates/hal_overlay.html')+'</aside>';
const {window:w}=new JSDOM(html,{url:'https://test.local:8443/',runScripts:'outside-only',pretendToBeVisual:true});
const el=id=>w.document.getElementById(id), sent=[], timers=new Map(), spoken=[];
let mic=null, serial=0, clock=0, holdSpeech=false, lastSpeech, preview, status='completed';
const flush=()=>new Promise(resolve=>setImmediate(resolve));
Object.defineProperty(w.performance,'now',{value:()=>clock});
w.setTimeout=(fn,ms)=>{timers.set(++serial,{fn,ms});return serial};
w.clearTimeout=id=>timers.delete(id);
function fire(ms) {
  const entry=[...timers].find(([,task])=>task.ms===ms);
  assert.ok(entry,'expected timer '+ms+' · '+el('reply').textContent);
  timers.delete(entry[0]);
  clock+=ms;
  entry[1].fn();
}
const scheduled=ms=>[...timers.values()].some(task=>task.ms===ms);
w.isSecureContext=true;
w.Audio=class {pause(){}};
w.SpeechRecognition=class {
  start(){assert.equal(mic,null);mic=this;this.onstart();this.onaudiostart()}
  stop(){mic=null}
  abort(){mic=null} // Deliberately no end events.
};
w.SpeechRecognition.prototype.processLocally=false;
w.SpeechSynthesisUtterance=class {constructor(text){this.text=text}};
w.speechSynthesis={getVoices:()=>[{lang:'en-US',localService:true}],cancel(){},speak(s){
  lastSpeech=s;
  spoken.push(s.text);
  if (!holdSpeech) s.onend();
}};
w.fetch=async(url,opts)=>{
  assert.equal(url,'/hal/windows');
  const data=JSON.parse(opts.body);
  sent.push(data);
  if (preview && data.phrase) return preview();
  const result=data.phrase?{label:data.phrase.startsWith('raise')?'Fully close driver window.':
    /half|%|percent/.test(data.phrase)?'Close first.':'Fully open driver window.',ticket:'ticket'}:
    data.clear?{job:'id'}:data.stop?{active_job:'id'}:{status};
  return {ok:true,json:async()=>result};
};
w.eval(read('static/hal.js'));
const result=(transcript,isFinal=true)=>({isFinal,0:{transcript}});
function tap() {
  assert.equal(mic,null);
  el('hal').click();
  assert.ok(mic);
  assert.equal(el('heard').textContent,'');
}
async function say(text) {
  if (!mic) tap();
  const old=mic;
  old.onresult({results:[result(text)]});
  await flush();
  assert.equal(mic,null);
  old.onresult({results:[result('lower all windows')]});
  old.onend();
  assert.ok(!scheduled(250),'mic must stay off after each command');
  assert.equal(mic,null);
}
async function test() {
  el('hal').click();
  assert.equal(el('wake-voice').checked,false);
  for (const [words,target] of [
    ['lower driver window','driver'],['Hey Hal, lower the driver’s side window please','driver'],
    ['Could you please lower uh the drivers window for me?','driver'],
    ['Hey Al, lower lower the the driver window down','driver'],['roll the passenger window down','passenger'],
    ['lower the dryer window','driver'],['open driver back window','driver rear'],
    ['lower window 1','driver'],['window one down','driver'],
    ['roll down window number two','passenger'],['open window #2','passenger'],
    ['window three down','rear driver'],['lower window 3','rear driver'],
    ['lower window four','rear passenger'],['roll window 4 down','rear passenger'],
    ['lower both rear windows','rear'],['open all windows','all'],['all windows down','all'],
    ['roll all four windows down','all'],['window 1 down','driver'],['lower window 1 and 2','front'],
    ['lower windows one and two','front'],['Windows 2 and 1 down','front'],
    ['roll down window 1 and window 2','front'],['windows 3 & 4 down','rear'],['window 1&2 down','front'],
    ['put windows number four and three down','rear']
  ]) {
    sent.length=0;
    await say(words);
    const phrase='lower '+target+' window'+(['all','front','rear'].includes(target)?'s':'');
    assert.deepEqual(sent,[{phrase}],words);
    assert.match(spoken.at(-1),/Moving windows.*Keep hands clear/);
    assert.equal(el('pending').hidden,true);
    assert.equal(el('window-stop').hidden,false);
    fire(3000);
    await flush();
    assert.deepEqual(sent,[{phrase},{clear:'ticket'},{job:'id'}]);
    assert.equal(el('window-stop').hidden,true);
  }
  for (const [words,target] of [
    ['all windows up','all windows'],['window 1 up','driver window'],['Window two up','passenger window'],
    ['raise window 1 and 2','front windows'],['roll windows #1 and #2 up','front windows'],
    ['raise window two and window one','front windows'],['windows three and four up','rear windows']
  ]) {
    sent.length=0;
    await say(words);
    assert.deepEqual(sent,[{phrase:'raise '+target}],words);
    assert.equal(el('pending').hidden,false);
    assert.ok(!scheduled(3000));
    el('no').click();
    assert.equal(sent.length,1);
  }
  sent.length=0;
  for (const bad of ['do not lower driver window',"don't lower window one",'lower window 0','lower window 5',
    'lower window 1 and 3','lower driver window up','open front','lower all',
    'raise windows 2 and 2','do not lower windows 1 and 2','lower windows 1 and 2 and 3',
    'window 1 down up','raise or lower windows one and two','windows 1 or 2 down',
    'lower window 1 and 2 except driver','lower windows 3 and 7','window 1 down and window 2 up','lower driver passenger window','lower window',
    'raise or lower window 1','lower window 2 25.5%','lower window 3 -1%','lower window 2 a little',
    'lower passenger window except driver','no lower the driver window','lower window one or window two']) {
    await say(bad);
    assert.deepEqual(sent,[],bad);
  }
  tap();
  mic.onresult({results:[result('lower window one',false)]});
  assert.ok(!scheduled(950));
  mic.onresult({results:[result('lower window one'),result('halfway',false)]});
  assert.deepEqual(sent,[]);
  const finishing=mic;
  finishing.onspeechend();
  assert.equal(mic,null);
  assert.deepEqual(sent,[]);
  finishing.onresult({resultIndex:1,results:[result('lower window one'),result('halfway')]});
  await flush();
  assert.equal(mic,null);
  assert.ok(!scheduled(250));
  assert.deepEqual(sent,[{phrase:'lower driver window halfway'}]);
  assert.match(el('question').textContent,/No jam protection/);
  assert.equal(scheduled(3000),false);
  await say('confirm');
  assert.equal(sent.length,1);
  el('yes').click();
  assert.equal(mic,null);
  assert.ok(!scheduled(250));
  assert.ok(scheduled(3000));
  await say('cancel');
  assert.equal(scheduled(3000),false);
  assert.equal(sent.length,1);
  await say('raise window 2');
  w.readCruiseTarget=()=>'50 mph';
  await say('what is my cruise target');
  assert.match(el('reply').textContent,/50 mph/);
  assert.equal(el('pending').hidden,true);
  await say('raise window 2');
  assert.equal(el('pending').hidden,false);
  assert.equal(scheduled(3000),false);
  await say('hands clear, raise window two');
  assert.deepEqual(sent.at(-1),{phrase:'raise passenger window'});
  assert.equal(el('pending').hidden,true);
  status='running';
  fire(3000);
  await flush();
  assert.deepEqual(sent.slice(-2),[{clear:'ticket'},{job:'id'}]);
  await say('stop');
  assert.deepEqual(sent.at(-1),{stop:true});
  assert.equal(el('window-stop').hidden,true);
  sent.length=0;
  holdSpeech=true;
  await say('open window 4');
  assert.ok(!scheduled(3000));
  const lateSpeech=lastSpeech;
  holdSpeech=false;
  el('window-stop').click();
  lateSpeech.onend();
  assert.equal(mic,null);
  assert.ok(!scheduled(250));
  assert.ok(!scheduled(3000));
  await say('lower window 2');
  await say('stop windows');
  assert.ok(!scheduled(3000));
  await say('lower window 3');
  tap(); // Cancel a queued movement immediately, before the next words arrive.
  assert.ok(!scheduled(3000));
  mic.onresult({results:[result('stop',false)]});
  mic.onend();
  assert.ok(!scheduled(3000));
  assert.equal(mic,null);
  assert.ok(!scheduled(250));
  await say('lower windows one and two halfway');
  assert.deepEqual(sent.at(-1),{phrase:'lower front windows halfway'});
  assert.ok(!scheduled(3000));
  el('no').click();
  let release;
  preview=()=>new Promise(resolve=>{release=resolve});
  await say('lower window 3');
  await say('cancel');
  release({ok:true,json:async()=>({label:'Fully open rear driver window.',ticket:'stale'})});
  await flush();
  assert.ok(!scheduled(3000));
  preview=async()=>({ok:false,json:async()=>({error:'Stop in Park.'})});
  await say('lower driver window');
  assert.match(el('reply').textContent,/Park/);
  preview=null;
  await say('lower driver window');
  clock+=2000;
  fire(3000);
  assert.match(el('reply').textContent,/expired/);
  await say('lower window 2');
  el('hal-close').click();
  assert.equal(mic,null);
  assert.ok(!scheduled(3000));
  el('hal').click();
  el('words').value='Hey Hal, lower passenger rear window 25%';
  el('ask').dispatchEvent(new w.Event('submit',{cancelable:true}));
  await flush();
  assert.deepEqual(sent.at(-1),{phrase:'lower passenger rear window 25%'});
  assert.equal(el('pending').hidden,false);
  el('yes').click();
  assert.ok(scheduled(3000));
  Object.defineProperty(w.document,'hidden',{value:true});
  w.document.dispatchEvent(new w.Event('visibilitychange'));
  assert.equal(mic,null);
  assert.ok(!scheduled(3000));
  assert.ok(sent.every(data=>data.phrase));
  console.log('Window recognition, warnings, clearance, cancellation and stop passed');
}
test().finally(()=>w.close());
