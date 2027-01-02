const clips=['rider','turn','rain','queue'];
const params=new URLSearchParams(location.search);
let token=0,requestPlay=true,ready=false,waiting=false;
function selection(attr,key){
 document.querySelectorAll('button[data-'+attr+']').forEach(el=>el.setAttribute('aria-pressed',String(el.dataset[attr]===key)))
}
function setLayout(mode){
 if(!['inset','split','solo'].includes(mode))mode='inset';
 stage.dataset.view=mode;selection('view',mode);size()
}
function setPose(top,road=false){
 overhead=top;driver=road;theta=0;tilt=.427;zoom=1;
 for(const [k,on] of [['chase',!top&&!road],['above',top],['driver',road]])$(k).setAttribute('aria-pressed',String(on));
 stage.dataset.camera=road?'road':'orbit';size();draw()
}
function sync(now){
 if(!ready||!Number.isFinite(now))return;
 clock=clamp(now,from,until-.0001);const time=clock-from;
 $('seek').value=time;
 const stamp=n=>'0:'+String(Math.floor(n)).padStart(2,'0');
 $('clock').textContent=stamp(time)+' / '+stamp(Math.round(until-from));
 draw();
}
function seek(sec,play=requestPlay){
 if(!ready)return;
 requestPlay=play;
 const target=clamp(from+sec,from,until-.05);
 // Seek inside the requested video frame even if the browser truncates to microseconds.
 v.currentTime=target+.000001;sync(target);if(play)resume();else v.pause()
}
function resume(){
 if(!ready)return;
 requestPlay=true;
 v.play().catch(err=>{if(err.name==='NotAllowedError'){requestPlay=false;$('message').textContent='Press play to watch'}});
}
function explainReview(open){
 if(!review)return;
 explain.hidden=!open;$('why').setAttribute('aria-expanded',String(open));
 if(open){if(ready)seek(clock-from,false);$('closeWhy').focus({preventScroll:true})}
}
if(review){
 $('why').onclick=()=>explainReview(explain.hidden);
 $('closeWhy').onclick=()=>{explainReview(false);$('why').focus({preventScroll:true})};
 prediction.onclick=()=>{plotPrediction=!plotPrediction;prediction.setAttribute('aria-pressed',String(plotPrediction));draw()};
 document.querySelectorAll('[data-jump]').forEach(button=>button.onclick=()=>{
  if(!ready||clip!=='turn')return;
  explainReview(false);seek(Number(button.dataset.jump)/20-from,false);$('play').focus({preventScroll:true})
 });
 document.addEventListener('keydown',e=>{if(e.key==='Escape'&&!explain.hidden)$('closeWhy').click()});
 document.addEventListener('pointerdown',e=>{if(!explain.hidden&&!explain.contains(e.target)&&!$('why').contains(e.target))explainReview(false)})
}
async function load(key,auto,first=false){
 const rev=++token;
 clip=clips.includes(key)?key:'rider';ready=false;requestPlay=auto;
 if(review){explainReview(false);review.hidden=true}
 for(const el of [mark,cue,pedal])if(el)el.hidden=true;
 v.pause();frames=[];data.frames=frames;
 selection('clip',clip);$('message').textContent='Loading drive…';
 v.src='/'+clip+'/view.mp4';v.load();v.playbackRate=Number($('rate').value);
 const metadata=new Promise((resolve,reject)=>{
  if(v.readyState>=1)resolve();
  else v.addEventListener('loadedmetadata',resolve,{once:true});
  v.addEventListener('error',reject,{once:true});
 });
 try{
  const body=await fetch('/'+clip+'.json');if(!body.ok)throw Error('Drive data unavailable');
  const rows=await body.json();await unpackSurface(rows);await metadata;
  if(rev!==token)return;
  frames=data.frames=rows;from=frames[0].i/20;until=(frames.at(-1).i+2)/20;
  $('seek').max=until-from-.05;
  if(until>v.duration+.05)throw Error('Incomplete recording');
  let frame=first&&params.has('frame')?Number(params.get('frame')):({rider:222,turn:460,rain:300,queue:90})[clip];
  if(!Number.isFinite(frame))frame=frames[0].i;
  if(review)review.hidden=!(clip==='turn'&&rows.some(r=>r.evidence));
  ready=true;seek(frame/20-from,auto);
  $('message').textContent='';
 }catch(err){if(rev===token)$('message').textContent='Could not load this drive. Choose another recording.'}
}
function animate(){
 if(ready&&!v.seeking&&!v.paused&&v.readyState>=2){
  if(v.currentTime>=until-.03)seek(0,true);
  else if(Math.abs(v.currentTime-clock)>.012)sync(v.currentTime)
 }
 requestAnimationFrame(animate)
}
v.addEventListener('seeked',()=>{if(ready&&v.currentTime>=from-.05&&v.currentTime<until)sync(v.currentTime)});
v.onended=()=>{if(ready)seek(0,true)};
function setPlaying(on){$('play').dataset.playing=String(on);$('play').setAttribute('aria-label',on?'Pause':'Play');if(on)$('message').textContent=''}
v.onplay=()=>setPlaying(true);v.onpause=()=>setPlaying(false);
$('play').onclick=()=>{if(!ready)return;if(v.paused)resume();else{requestPlay=false;v.pause();sync(v.currentTime)}};
$('replay').onclick=()=>seek(0,true);
$('seek').oninput=e=>seek(Number(e.target.value),requestPlay);
$('rate').onchange=e=>{v.playbackRate=Number(e.target.value)};
$('full').onclick=()=>document.fullscreenElement?document.exitFullscreen():document.documentElement.requestFullscreen?.();
$('driver').onclick=()=>setPose(false,true);
$('survey').onclick=()=>{
 showSurvey=!showSurvey;
 $('survey').setAttribute('aria-pressed',String(showSurvey));
 $('survey').textContent=showSurvey?'Hide surveyed cars':'Show surveyed cars';draw()
};
$('chase').onclick=()=>setPose(false);$('above').onclick=()=>setPose(true);
for(const a of document.querySelectorAll('button[data-view]'))a.onclick=()=>setLayout(a.dataset.view);
for(const a of document.querySelectorAll('button[data-clip]'))a.onclick=()=>{if(a.dataset.clip===clip)seek(0,true);else load(a.dataset.clip,true)};
canvas.onpointerdown=e=>{drag=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId)};
canvas.onpointerup=canvas.onpointercancel=()=>{drag=null};
canvas.onpointermove=e=>{if(!drag)return;if(driver)setPose(false);if(overhead){overhead=false;tilt=1.37}
 theta+=.008*(e.clientX-drag[0]);tilt=clamp(tilt+.005*(e.clientY-drag[1]),.18,1.53);
 drag=[e.clientX,e.clientY];$('chase').setAttribute('aria-pressed','false');$('above').setAttribute('aria-pressed','false');draw()};
canvas.onwheel=e=>{e.preventDefault();if(driver)return;zoom=clamp(zoom*Math.exp(-e.deltaY*.001),.55,2.0);draw()};
canvas.ondblclick=()=>setPose(false);
document.onkeydown=e=>{if(e.target.matches('button,select,input,summary,a'))return;
 if(e.code==='Space'){e.preventDefault();$('play').click()}
 if(e.key==='ArrowLeft'||e.key==='ArrowRight'){e.preventDefault();seek(clock-from+(e.key==='ArrowRight'?1:-1)*.1,false)}
};
new ResizeObserver(size).observe(canvas);
setLayout(params.get('view'));setPose(params.get('pose')==='top',params.get('pose')==='driver');requestAnimationFrame(animate);
load(params.get('clip'),!params.has('pause'),true);

const libraryMenu=$('library');
document.addEventListener('pointerdown',e=>{
 if(!libraryMenu.contains(e.target))libraryMenu.open=false;
});
document.addEventListener('keydown',e=>{
 if(e.key==='Escape'&&libraryMenu.open){libraryMenu.open=false;libraryMenu.querySelector('summary').focus()}
});
