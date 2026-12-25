// Run from the checkout with Node and jsdom 24.
const {JSDOM} = require('jsdom');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const root = 'selfdrive/frogpilot/fleetmanager/';
const html = fs.readFileSync(root+'templates/hal.html','utf8');
const js = fs.readFileSync(root+'static/hal.js','utf8');
const wait = ms => new Promise(resolve=>setTimeout(resolve,ms));
async function run() {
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
