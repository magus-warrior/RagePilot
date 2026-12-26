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
  if (!hasLocal) {
    w.confirm=()=>true;
    el('wake').click();
    assert.equal(el('browser-speech').checked,true);
    assert.ok(active);
    el('wake').click();
    assert.equal(active,null);
  }
  dom.window.close();
}
async function run() {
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
    assert.equal(active,null); spoken.push(s.text); s.onend();
  }};
  w.Audio=class{play(){this.onended?.();return Promise.resolve()} pause(){}};
  w.fetch=async (url, opts)=>{
    calls.push(url);
    assert.ok(['/hal/status','/hal/question'].includes(url));
    return {ok:true,json:async()=>({selected:'MacroStiff',fresh:false,active:false})};
  };
  w.navigate=path=>nav.push(path);
  w.eval(js.replace('location.assign(action.path)','window.navigate(action.path)'));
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
  say('Hey Hal set cruise to 50');
  await wait(300);
  assert.match(el('reply').textContent,/No change/);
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
