'use strict';
(() => {
  const el = id => document.getElementById(id);
  const canvas = el('road'), ctx = canvas.getContext('2d', {alpha:false});
  const headers = {'X-Apex-Replay':'1'};
  const cache = new Map();
  let clip=null, index=0, lastDrawn=-1, playback=false, boxes=true, rate=1, generation=0;
  let timer, poll, expiry, nextDue=0, seq=0, waiting=false;
  let runs=[], trafficOnly=false, indexed=false;
  const visible = name => {
    for(const id of ['login','viewer','loading']) el(id).hidden = id!==name;
  };
  function dispose(record) {
    record.abort.abort();
    record.bitmap?.close();
  }
  function stop() {
    playback=false;
    waiting=false;
    clearTimeout(timer);
    el('play').textContent='Play';
  }
  function reset() {
    stop();
    expanded(false);
    if(document.fullscreenElement)document.exitFullscreen().catch(()=>{});
    clearTimeout(expiry);
    clearTimeout(poll);
    ++generation;
    ++seq;
    for(const record of cache.values()) dispose(record);
    cache.clear();
    ctx.clearRect(0,0,canvas.width,canvas.height);
    clip=null;
    runs=[];
    indexed=false;
    trafficOnly=false;
    el('traffic').hidden=true;
    el('chapters').replaceChildren();
    lastDrawn=-1;
    index=0;
  }
  function locked(text='') {
    reset();
    visible('login');
    el('error').textContent=text;
    el('code').value='';
    el('code').focus();
  }
  function failure() {
    reset();
    visible('loading');
    el('progressText').textContent='Playback interrupted. Refresh while the Pi is serving the recording.';
    el('bar').hidden=true;
  }
  async function request(path,options={}) {
    return fetch(path,{cache:'no-store',credentials:'same-origin',headers,...options});
  }
  function load(i) {
    if(cache.has(i)) return cache.get(i).promise;
    const entry={abort:new AbortController(),bitmap:null};
    cache.set(i,entry);
    entry.promise=(async()=>{
      const r=await request('/frame/'+i,{signal:entry.abort.signal});
      if(r.status===401) { locked('Your viewing session ended.'); return; }
      if(!r.ok || r.headers.get('Content-Type')!=='image/jpeg') throw Error('Frame unavailable');
      const bitmap=await createImageBitmap(await r.blob());
      if(cache.get(i)!==entry) { bitmap.close(); return; }
      entry.bitmap=bitmap;
      return bitmap;
    })().catch(()=>{ if(cache.get(i)===entry) cache.delete(i); return null; });
    return entry.promise;
  }
  function timeAt(i) {
    const s=Math.floor(i/clip.fps);
    return Math.floor(s/60)+':'+String(s%60).padStart(2,'0');
  }
  // Traffic is a frame selection based on people and vehicles. A detection
  // does not establish that either the camera or the object is moving.
  function setMode(enabled) {
    trafficOnly=enabled && runs.length>0;
    el('only').setAttribute('aria-pressed',String(trafficOnly));
    el('mode').textContent=trafficOnly?'Skipping gaps · people and vehicles':'Jump to people and vehicles';
  }
  function nextFrame(from) {
    if(!trafficOnly)return from;
    const run=runs.find(s=>s.end>=from);
    return run?Math.max(run.begin,from):clip.total;
  }
  function jump(i) {
    if(!clip)return;
    stop();
    index=Math.max(0,Math.min(clip.total-1,i));
    if(document.hidden)show(index);
    else toggle();
  }
  function address() {
    if(!clip?.ready)return;
    if(location.hash==='#traffic' && runs.length) {
      setMode(true);
      return runs[0].begin;
    }
    const match=/^#t=(\d{1,4}(?:\.\d{1,2})?)$/.exec(location.hash);
    if(match){
      setMode(false);
      return Math.min(clip.total-1,Math.floor(Number(match[1])*clip.fps));
    }
  }
  function chapters() {
    if(indexed || !clip.ready)return;
    indexed=true;
    const kinds=new Set([0,1,2,3,5,7]);
    const margin=Math.floor(clip.fps*0.6);
    for(const [i,frame] of clip.frames.entries()) {
      if(!frame.objects.some(([,k,s])=>kinds.has(k)&&s>=0.25))continue;
      const last=runs.at(-1), begin=Math.max(0,i-margin), end=Math.min(clip.total-1,i+margin);
      if(last && begin<=last.end+1) last.end=end;
      else runs.push({begin,end,first:i});
    }
    if(!runs.length)return;
    for(const run of runs) {
      const button=document.createElement('button');
      button.textContent=timeAt(run.first);
      button.setAttribute('aria-label','Jump to traffic at '+button.textContent);
      button.onclick=()=>jump(run.begin);
      run.button=button;
      el('chapters').append(button);
    }
    el('traffic').hidden=false;
    setMode(false);
  }
  function paint(i,image) {
    const data=clip.frames[i], w=image.width, h=image.height;
    if(data.frame!==i+clip.start || data.preview[0]!==w || data.preview[1]!==h) throw Error('Wrong frame');
    if(canvas.width!==w || canvas.height!==h) { canvas.width=w; canvas.height=h; }
    ctx.drawImage(image,0,0);
    const counts=new Map(), labels=[];
    const scale=Math.max(0.7,w/1150), th=Math.round(22*scale);
    ctx.font='bold '+Math.round(14*scale)+'px system-ui';
    ctx.textBaseline='middle';
    for(const [id,kind,score,l,t,r,b] of [...data.objects].sort((a,b)=>b[2]-a[2])) {
      const name=clip.classes[kind];
      if(!name || score<0.25 || !(l>=0&&l<r&&r<=1&&t>=0&&t<b&&b<=1)) continue;
      counts.set(name,1+(counts.get(name)||0));
      if(!boxes) continue;
      const color=kind===9||kind===11?'#ffd57f':kind===0||kind===1||kind===3?'#8ecbff':'#72efbd';
      const x=l*w, y=t*h, rw=(r-l)*w, rh=(b-t)*h;
      ctx.lineWidth=4*scale;
      ctx.strokeStyle='#071a25b3';
      ctx.strokeRect(x,y,rw,rh);
      ctx.lineWidth=2*scale;
      ctx.strokeStyle=color;
      ctx.strokeRect(x,y,rw,rh);
      const text=name+'  '+id, tw=Math.ceil(ctx.measureText(text).width)+14;
      const choices=[[x,y-th],[x,y+rh],[x+rw-tw,y-th],[x+rw-tw,y+rh],[x+rw+3,y],[x-tw-3,y]];
      for(const [left,top] of choices) {
        const px=Math.round(Math.min(w-tw,Math.max(0,left))),py=Math.round(top);
        if(py<0||py+th>h||labels.some(o=>px<o.x+o.w+2&&px+tw+2>o.x&&py<o.y+th+2&&py+th+2>o.y)) continue;
        labels.push({x:px,y:py,w:tw,color,text});
        break;
      }
    }
    for(const o of labels) {
      ctx.fillStyle=o.color; ctx.fillRect(o.x,o.y,o.w,th);
      ctx.fillStyle='#07191d'; ctx.fillText(o.text,o.x+7,o.y+th*0.48);
    }
    el('frame').textContent='Frame '+(data.frame+1)+' / '+(clip.start+(clip.ready?clip.total:clip.count));
    el('objects').textContent=Array.from(counts,([key,n])=>key+' × '+n).join('  ·  ')||'No matching detections';
    el('clock').textContent=timeAt(i)+' / '+timeAt(clip.ready?clip.total:clip.count);
    el('seek').value=i;
    for(const run of runs)run.button.setAttribute('aria-current',String(run.begin<=i&&i<=run.end));
    el('buffer').hidden=true;
    lastDrawn=i;
  }
  async function show(i) {
    if(!clip) return;
    const mine=++seq, gen=generation;
    index=Math.min(clip.total-1,Math.max(0,i));
    waiting=false;
    for(const [key,value] of cache) {
      if(key<index-1||key>index+7) {cache.delete(key);dispose(value);}
    }
    const wanted=load(index);
    for(let n=index+1;n<Math.min(clip.total,index+7);n++) load(n);
    const marker=setTimeout(()=>{if(mine===seq)el('buffer').hidden=false;},220);
    const image=await wanted;
    clearTimeout(marker);
    if(mine!==seq || gen!==generation || !clip) return;
    if(!image) return failure();
    try {paint(index,image);} catch {return failure();}
    if(playback) {
      const next=nextFrame(index+1);
      if(next>=clip.total) {
        if (!clip.ready) {waiting=true;return;}
        stop();el('play').textContent='Replay';return;
      }
      const interval=1000/(rate*clip.fps);
      nextDue=Math.max(nextDue+interval,performance.now()-interval);
      timer=setTimeout(()=>{if(playback&&mine===seq)show(next);},Math.max(0,nextDue-performance.now()));
    }
  }
  function toggle() {
    if(!clip) return;
    if(playback) return stop();
    playback=true;
    el('play').textContent='Pause';
    nextDue=performance.now();
    const start=nextFrame(index);
    show(clip.ready && (start>=clip.total || nextFrame(start+1)>=clip.total)?nextFrame(0):start);
  }
  function progress() {
    el('seek').max=clip.total-1;
    chapters();
    const model=clip.backend==='int8'?'RK3588 NPU':'CPU FP16';
    const state=clip.ready?'20 fps':'Analyzing '+clip.total+' / '+clip.count;
    el('source').textContent=clip.frames[0].size.join(' × ')+'  ·  '+state+'  ·  '+model;
  }
  async function more() {
    const gen=generation, after=clip.total;
    try {
      const r=await request('/more/'+after);
      if(gen!==generation) return;
      if(r.status===401) return locked('Your viewing session ended.');
      if(!r.ok) throw Error('Replay unavailable');
      const chunk=await r.json();
      if(gen!==generation) return;
      if(chunk.offset!==after || chunk.frames.length+after!==chunk.total ||
         chunk.start!==clip.start || chunk.total>clip.count) throw Error('Incorrect progress');
      clip.frames.push(...chunk.frames);
      clip.total=chunk.total;
      clip.ready=chunk.ready;
      progress();
      const requested=address();
      if(requested!==undefined) {
        jump(requested);
      } else if(playback && waiting && index+1<clip.total) {
        waiting=false;
        nextDue=performance.now();
        show(index+1);
      } else if(playback && waiting && clip.ready) {
        stop();el('play').textContent='Replay';
      }
      if(!clip.ready) poll=setTimeout(more,300);
    } catch {if(gen===generation)failure();}
  }
  async function init() {
    const gen=generation;
    const response=await request('/info');
    if(gen!==generation)return;
    if(response.status===401) return locked();
    if(!response.ok) return failure();
    const value=await response.json();
    if(!value.ready && !value.frames.length) {
      visible('loading');
      el('progressText').textContent='Analyzing recorded images on the Pi. '+value.total+' / '+value.count+' frames.';
      el('bar').max=value.count;el('bar').value=value.total;
      timer=setTimeout(()=>init().catch(failure),300); return;
    }
    if(!value.total||value.total!==value.frames.length) return failure();
    clip=value;
    el('lock').hidden=!clip.lan;
    if(clip.lan)expiry=setTimeout(()=>locked('Your viewing session ended.'),Math.max(0,clip.expires)*1000);
    progress();
    if(!clip.ready) poll=setTimeout(more,300);
    visible('viewer');
    await show(address()??0);
    if(clip&&!playback&&!document.hidden)toggle();
  }
  async function submit() {
    const code=el('code').value.trim();el('code').value='';
    const response=await request('/unlock',{method:'POST',body:code});
    if(!response.ok) return locked('Code invalid or expired. Try a fresh code.');
    await init();
  }
  el('unlock').onclick=()=>submit().catch(failure);
  el('code').onkeydown=e=>{if(e.key==='Enter')submit().catch(failure);};
  el('lock').onclick=()=>{locked();request('/lock',{method:'POST'}).catch(()=>{});};
  el('play').onclick=canvas.onclick=toggle;
  el('speed').onclick=()=>{rate=rate===1?0.5:rate===0.5?0.25:1;el('speed').textContent=rate+'×';};
  el('only').onclick=()=>{
    setMode(!trafficOnly);
    if(trafficOnly)jump(nextFrame(index)>=clip.total?nextFrame(0):nextFrame(index));
    else if(playback)jump(index);
  };
  window.addEventListener('hashchange',()=>{
    const start=address();
    if(start!==undefined)jump(start);
  });
  el('seek').oninput=()=>{stop();setMode(false);show(Number(el('seek').value));};
  el('back').onclick=()=>{stop();setMode(false);show(index-1);};
  el('next').onclick=()=>{stop();setMode(false);show(index+1);};
  el('boxes').onclick=()=>{
    boxes=!boxes;
    el('boxes').textContent=boxes?'Boxes on':'Boxes off';
    el('boxes').setAttribute('aria-pressed',String(boxes));
    const image=cache.get(lastDrawn)?.bitmap;
    if(image)paint(lastDrawn,image);
  };
  function expanded(on) {
    el('stage').classList.toggle('expanded',on);
    el('full').textContent=on?'Exit full screen':'Full screen';
  }
  el('full').onclick=()=>{
    const open=el('stage').classList.contains('expanded');
    expanded(!open);
    // Keep the player viewport usable even on mobile or embedded browsers
    // that decline the native fullscreen request.
    if (open && document.fullscreenElement) document.exitFullscreen().catch(()=>{});
    if (!open && document.fullscreenEnabled) el('stage').requestFullscreen().catch(()=>{});
  };
  document.addEventListener('fullscreenchange',()=>expanded(Boolean(document.fullscreenElement)));
  document.addEventListener('keydown',e=>{if(e.key==='Escape')expanded(false);});
  document.addEventListener('keydown',e=>{
    if(!clip || e.target.matches('input,button'))return;
    if(e.code==='Space'){e.preventDefault();toggle();}
    if(e.code==='ArrowLeft')el('back').click();
    if(e.code==='ArrowRight')el('next').click();
  });
  document.addEventListener('visibilitychange',()=>{if(document.hidden)stop();});
  window.addEventListener('pagehide',reset);
  window.addEventListener('pageshow',e=>{if(e.persisted)init().catch(failure);});
  init().catch(failure);
})();
