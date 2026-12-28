const {JSDOM}=require('jsdom'),fs=require('fs'),assert=require('node:assert/strict');
const read=path=>fs.readFileSync('selfdrive/frogpilot/fleetmanager/'+path,'utf8');
const {window:w}=new JSDOM('<body data-screenless data-cruise-units="mph"><button id="hal"></button><aside id="hal-panel" hidden><button id="hal-close"></button>'+read('templates/hal_overlay.html')+'</aside>'+read('templates/cruise.html'),{url:'https://test.local:8443/',runScripts:'outside-only',pretendToBeVisual:true});
const el=id=>w.document.getElementById(id);
w.isSecureContext=true;
let mic;
w.SpeechRecognition=class { start(){mic=this;this.onstart();this.onaudiostart()} abort(){mic=null} };
w.SpeechRecognition.prototype.processLocally=false;
w.Audio=class {pause(){}};
let calls=[];
w.fetch=async(url,opts)=>{
  assert.equal(url,'/ragepilot/cruise');
  calls.push(JSON.parse(opts.body));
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
  assert.ok(mic && mic!==first);
  for(const phrase of ['set cruise to fifty','Hey Hal set MAX to 50']){
    say(phrase,false);
    assert.equal(el('heard').textContent,phrase);
    assert.equal(dialog.open,false);
    say(phrase,true);
    await new Promise(resolve=>setTimeout(resolve,10));
    assert.equal(dialog.open,true);
    assert.equal(el('max-speed').value,'50');
    assert.equal(mic,null);
    dialog.close();
    el('hal').click();
    el('hal').click();
    el('hal').click();
    assert.ok(mic);
  }
  assert.deepEqual(calls,[{action:'choices'},{action:'choices'}]);
  console.log('Screenless voice repeat and MAX review passed');
})().finally(()=>w.close());
