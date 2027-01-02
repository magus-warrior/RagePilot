const {JSDOM}=require('jsdom'),fs=require('fs'),assert=require('node:assert/strict');
const read=path=>fs.readFileSync('selfdrive/frogpilot/fleetmanager/'+path,'utf8');
const {window:w}=new JSDOM('<body data-screenless data-cruise-units="mph"><button id="hal"></button><aside id="hal-panel" hidden><button id="hal-close"></button>'+read('templates/hal_overlay.html')+'</aside>'+read('templates/cruise.html'),{url:'https://test.local:8443/',runScripts:'outside-only',pretendToBeVisual:true});
const el=id=>w.document.getElementById(id);
w.isSecureContext=true;
let mic;
w.SpeechRecognition=class { start(){mic=this;this.onstart();this.onaudiostart()} abort(){mic=null} };
w.SpeechRecognition.prototype.processLocally=false;
w.Audio=class {pause(){}};
let calls=[], settings=[], prompts=0;
w.confirm=()=>{prompts++;return true};
w.fetch=async(url,opts)=>{
  const body=JSON.parse(opts.body);
  if (url==='/ragepilot/controls') {
    settings.push(body);
    const [key,value]=Object.entries(body)[0];
    return {ok:true,json:async()=>key==='speed_limit_controller'?{values:{[key]:!value},queued:{[key]:value}}:{values:body,queued:{}}};
  }
  assert.equal(url,'/ragepilot/cruise');
  calls.push(body);
  if (body.ticket) return {ok:true,json:async()=>({paired:true,applied:true})};
  return {ok:true,json:async()=>({paired:true,available:true,current:78,low:75,high:84,ticket:'42'})};
};
const dialog=el('max-dialog');
dialog.showModal=()=>dialog.open=true;
dialog.close=()=>{dialog.open=false;dialog.onclose()};
w.eval(read('static/cruise.js'));
w.eval(read('static/hal.js'));
const say=(transcript,isFinal)=>mic.onresult({results:[{isFinal,0:{transcript}}]});
(async()=>{
  el('hal').click();
  const first=mic;
  say('Hey Hal',true);
  first.onend();
  await new Promise(resolve=>setTimeout(resolve,800));
  assert.equal(mic,null);
  const phrases=['set speed to 50','set cruise to 50','set cruise to fifty','Hey Hal set MAX to 50',
    'Hey Al, set my speed to fifty.','Please set the cruise control speed at 50 mph.',
    'Could you set my cruise speed to fifty miles an hour?', 'set speed to to 50'];
  for(const phrase of phrases){
    el('hal').click();
    assert.ok(mic && mic!==first);
    say(phrase,false);
    assert.equal(el('heard').textContent,phrase);
    assert.ok(!dialog.open);
    say(phrase,true);
    await new Promise(resolve=>setTimeout(resolve,10));
    assert.ok(!dialog.open);
    assert.equal(el('reply').textContent,'MAX set to 50 mph.');
    assert.equal(mic,null);
  }
  for(const phrase of ['set speed to 50 or 60','do not set cruise to 50','set speed to -50',
      'set my speed to 50.5','set cruise to 250','set speed to 50 and lower window 1']){
    el('hal').click();
    say(phrase,true);
    assert.equal(mic,null);
    assert.ok(!dialog.open,phrase);
  }
  assert.deepEqual(calls,phrases.flatMap(()=>[{action:'choices'},{ticket:'42',speed:50,unit:'mph'}]));
  // Out of reach opens the choices. One tap sets a speed.
  calls=[];
  el('hal').click();
  say('set speed to 70',true);
  await new Promise(resolve=>setTimeout(resolve,20));
  assert.equal(dialog.open,true);
  assert.match(el('max-state').textContent,/70 mph is out of reach/);
  assert.ok(calls.every(call=>!call.ticket));
  const speeds=[...el('max-presets').children];
  assert.deepEqual(speeds.map(b=>b.textContent),['47','48','49','50','51','52'].map(n=>n+' mph'));
  speeds[4].click();
  await new Promise(resolve=>setTimeout(resolve,10));
  assert.deepEqual(calls.at(-1),{ticket:'42',speed:51,unit:'mph'});
  dialog.close();
  // A new tap before the device answers cancels the spoken speed.
  calls=[];
  el('hal').click();
  say('set speed to 50',true);
  el('hal').click();
  await new Promise(resolve=>setTimeout(resolve,10));
  assert.deepEqual(calls,[{action:'choices'}]);
  el('hal-close').click();
  for (const [phrase,body,answer] of [['set driving to relaxed',{personality:'2'},/Relaxed driving/],
      ['switch steering to apex',{steering_mode:'apex'},/Apex steering saved/],
      ['turn off speed limiter',{speed_limit_controller:false},/when you cancel cruise/]]) {
    el('hal').click();
    say(phrase,false);
    assert.equal(settings.length,0);
    say(phrase,true);
    await new Promise(resolve=>setTimeout(resolve,10));
    assert.deepEqual(settings.splice(0),[body]);
    assert.match(el('reply').textContent,answer);
  }
  assert.ok(prompts<=1,'browser speech is approved once');
  console.log('Screenless voice repeat and direct MAX passed');
})().finally(()=>w.close());
