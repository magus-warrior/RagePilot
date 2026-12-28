// Exercise Hal's actual recognition callbacks. Print only the simulated decisions.
const {JSDOM}=require('jsdom');
const html=require('node:fs').readFileSync(__dirname+'/../../hal-demo.html','utf8');
const {window:w}=new JSDOM(html,{url:'https://bench.test/',runScripts:'dangerously',pretendToBeVisual:true,
  beforeParse(win){
    win.isSecureContext=true;
    win.Audio=class {pause(){}};
    win.SpeechRecognition=class {
      start(){win.mic=this;this.onstart();}
      abort(){win.mic=null;}
    };
    win.SpeechRecognition.prototype.processLocally=false;
    win.fetch=()=>{throw Error('Network not allowed');};
  }});
const el=id=>w.document.getElementById(id);
el('spoken').checked=el('wake-voice').checked=false;
el('wake').click();
const say=transcript=>w.mic.onresult({results:[{isFinal:true,0:{transcript}}]});
say('Hey Hal set cruise to fifty');
say('yes');
say('Hey Hal turn on speed limiter with offset');
say('yes');
const steps=[];
for(const transcript of process.argv.slice(2)){
  say(transcript);
  steps.push({question:el('pending').hidden?null:el('question').textContent,state:el('drive-simulation').textContent});
}
w.close();
console.log(JSON.stringify(steps));
