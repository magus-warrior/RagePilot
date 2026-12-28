const {JSDOM}=require('jsdom');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const root='selfdrive/frogpilot/fleetmanager/';
const read=name=>fs.readFileSync(root+name,'utf8');
const dom=new JSDOM(read('templates/hal.html'),{url:'https://test.local:8443/hal',runScripts:'outside-only',pretendToBeVisual:true});
const w=dom.window, el=id=>w.document.getElementById(id), sent=[];
w.isSecureContext=true;
w.Audio=class {pause(){}};
w.fetch=async (url,opts)=>{
  assert.equal(url,'/hal/windows');
  const data=JSON.parse(opts.body);
  sent.push(data);
  return {ok:true,json:async()=>data.phrase?{label:'Close first.',ticket:'ticket'}:data.clear?{job:'id'}:{status:'running'}};
};
w.eval(read('static/hal.js'));
el('spoken').checked=false;
async function ask(words) {
  el('words').value=words;
  el('ask').dispatchEvent(new w.Event('submit',{cancelable:true}));
  await new Promise(resolve=>setTimeout(resolve,10));
}
(async()=>{
  await ask('Hey Hal, lower passenger rear window 25%');
  assert.equal(el('pending').hidden,false,el('reply').textContent);
  assert.match(el('question').textContent,/No jam protection/);
  await ask('confirm');
  assert.equal(sent.length,1);
  el('yes').click();
  await new Promise(resolve=>setTimeout(resolve,10));
  assert.deepEqual(sent[1],{clear:'ticket'});
  assert.deepEqual(sent[2],{job:'id'});
  el('window-stop').click();
  assert.deepEqual(sent[3],{stop:true});
  await new Promise(resolve=>setTimeout(resolve,10));
  assert.equal(el('window-stop').hidden,true);
  console.log('Window confirmation and stop passed');
})().finally(()=>w.close());
