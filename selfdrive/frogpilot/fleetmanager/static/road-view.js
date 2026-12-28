'use strict';
// World coordinates are metres forward and right of the vehicle.
(() => {
  const canvas=document.getElementById('road-view');
  if (!canvas) return;
  const ctx=canvas.getContext('2d'), scene=canvas.parentElement;
  const wheel=document.querySelector('.signals svg');
  const clamp=(n,a,b)=>Math.max(a,Math.min(n,b));
  let previous, target, received=0, frameTime=0, raf=0;
  const reduced=matchMedia('(prefers-reduced-motion: reduce)');
  const {draw,blend,overlay}=window.roadRenderer(canvas);
  const $=id=>document.getElementById(id);
  let noticeUntil=0;
  const note=text=>{ if (!text && performance.now()<noticeUntil) return; if ($('view-note').textContent!==text) $('view-note').textContent=text; };
  let driving=false, visible=false, video=false, stream=null, lastImage=0, lastSample=0;
  const secure=location.protocol==='https:' && location.port==='8443';
  function stopStream() {
    if (stream) stream.abort();
    stream=null;
    lastImage=0;
  }
  function clear() {
    canvas.hidden=true;
    scene.dataset.live='false';
    wheel.style.transform='';
    cancelAnimationFrame(raf);
    raf=0;
  }
  if (canvas.id==='road-view' && canvas.hasAttribute('data-replay')) {
    window.replayRenderer={draw,blend,overlay};
    return;
  }
  const demoButton=$('road-demo') || document.createElement('button');
  if (!$('road-demo')) {
    demoButton.id='road-demo';
    demoButton.hidden=true;
    demoButton.textContent='▶ 3D Demo';
    canvas.after(demoButton);
  }
  let demo=false, demoStart=0, parkedAt=-Infinity, openDemo=location.search==='?demo=1';
  function setDemo(enabled) {
    if (demo===enabled) return;
    demo=enabled;
    demoButton.textContent=demo?'■ Stop demo · Simulated':'▶ 3D Demo';
    demoButton.setAttribute('aria-pressed',String(demo));
    clear();
    if (demo) {
      choose(false);
      note('');
      demoStart=frameTime=performance.now();
      raf=requestAnimationFrame(animate);
    }
  }
  demoButton.onclick=()=>setDemo(!demo && performance.now()-parkedAt<2400);
  const demoSample=window.roadRenderer.demoSample;
  function animate(now) {
    raf=0;
    if (demo) {
      if (now-parkedAt>2400 || !visible || document.hidden || driving) {
        demoButton.hidden=true;
        return setDemo(false);
      }
      canvas.hidden=false;
      scene.dataset.live='true';
      draw(demoSample((now-demoStart)/1000),clamp((now-frameTime)/1000,0,.08));
      frameTime=now;
      raf=requestAnimationFrame(animate);
      return;
    }
    if (!visible || document.hidden || !driving || !target) return clear();
    if (now-received>850) {
      clear();
      note('Waiting for fresh road data');
      return;
    }
    const dt=Math.max(0,Math.min(.08,(now-frameTime)/1000));
    frameTime=now;
    if (!video) {
      canvas.hidden=false;
      scene.dataset.live='true';
      draw(blend(previous,now-received>350?{...target,traffic:[]}:target,reduced.matches?1:clamp((now-received)/190,0,1)),reduced.matches?0:dt);
    }
    raf=requestAnimationFrame(animate);
  }
  function image(frame) {
    if (!video || !driving || !visible || document.hidden) return;
    canvas.hidden=false;
    scene.dataset.live='true';
    const w=frame.displayWidth,h=frame.displayHeight;
    if (canvas.width!==w || canvas.height!==h) { canvas.width=w; canvas.height=h; }
    canvas.style.objectFit='contain';
    ctx.setTransform(1,0,0,1,0,0);
    ctx.drawImage(frame,0,0,w,h);
    lastImage=performance.now();
    if (!target || lastImage-received>850) return note('Camera · waiting for road telemetry');
    if (!target.road.pose) return note('Camera · waiting for calibration');
    if (Math.abs(frame.timestamp-target.road.frame)>6) return note('Camera · waiting for synchronized telemetry');
    note('');
    overlay(target,w,h);
  }
  function fallback(message) {
    choose(false);
    noticeUntil=performance.now()+4500;
    note(message);
  }
  async function camera() {
    if (stream || !video || !visible || document.hidden || !driving) return;
    const controller=stream=new AbortController();
    const {signal}=controller;
    let decoder, buffer=new Uint8Array(0), sync=false;
    lastImage=performance.now();
    note('Connecting to road camera…');
    const timeout=setInterval(()=>{
      if (!signal.aborted && performance.now()-lastImage>(sync?1400:5200)) fallback('Camera timed out · 3D selected');
    },300);
    try {
      const res=await fetch('/road/live',{method:'POST',signal,cache:'no-store'});
      if (res.status===403) return fallback('Pair this phone in Cruise first');
      if (!res.ok) throw Error();
      decoder=new VideoDecoder({
        output(frame) { try { if (!signal.aborted) image(frame); } finally { frame.close(); } },
        error() { if (!signal.aborted) fallback('H.264 playback unavailable · 3D selected'); }
      });
      decoder.configure({codec:'avc1.64001f',optimizeForLatency:true});
      const reader=res.body.getReader();
      while (!signal.aborted) {
        const {done,value}=await reader.read();
        if (done) throw Error();
        const bytes=new Uint8Array(buffer.length+value.length);
        bytes.set(buffer); bytes.set(value,buffer.length);
        buffer=bytes;
        while (buffer.length>=9) {
          const header=new DataView(buffer.buffer,buffer.byteOffset,9);
          const size=header.getUint32(0), id=header.getUint32(4), key=header.getUint8(8);
          if (!size || size>1024*1024) throw Error();
          if (buffer.length<9+size) break;
          if (decoder.decodeQueueSize>4) sync=false;
          else if (key || sync) {
            sync=true;
            decoder.decode(new EncodedVideoChunk({type:key?'key':'delta', timestamp:id,data:buffer.subarray(9,9+size)}));
          }
          buffer=buffer.subarray(9+size);
        }
      }
    } catch {
      if (!signal.aborted) fallback('Camera unavailable · 3D selected');
    } finally {
      clearInterval(timeout);
      if (decoder && decoder.state!=='closed') decoder.close();
    }
  }
  function choose(useVideo) {
    noticeUntil=0;
    if (useVideo && !secure) { location.href='https://'+location.hostname+':8443/#drive'; return; }
    if (useVideo && !window.VideoDecoder) return fallback('Camera needs a browser supporting WebCodecs');
    if (video!==useVideo) {stopStream();clear();}
    video=useVideo;
    canvas.style.objectFit=video?'contain':'fill';
    $('graphics').setAttribute('aria-pressed',String(!video));
    $('video-view').setAttribute('aria-pressed',String(video));
    note(driving?'':'Waiting for an active drive');
    if (video) camera();
    if (!video && !raf && target) raf=requestAnimationFrame(animate);
  }
  $('graphics').onclick=()=>{setDemo(false);choose(false);};
  $('video-view').onclick=()=>{setDemo(false);choose(true);};
  $('focus-road').onclick=()=>{
    const expanded=scene.parentElement.classList.toggle('road-focus');
    $('focus-road').setAttribute('aria-label',expanded?'Restore gauges':'Expand road view');
  };
  const standby=$('standby');
  async function standbySetting(body) {
    standby.disabled=true;
    if (!secure) return;
    try {
      const res=await fetch('/road/standby',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
      if (res.status===403) throw Error('Pair this phone in Cruise to change standby.');
      const result=await res.json();
      if (!res.ok) throw Error(result.error);
      standby.textContent=result.enabled?'On':'Off';
      standby.setAttribute('aria-checked',String(result.enabled));
      standby.setAttribute('role','switch');
      $('standby-note').textContent='Blanks the onroad screen after timeout. Touch, alerts and engagement changes wake it. Applies even without a phone.';
      standby.disabled=driving;
    } catch(e) { $('standby-note').textContent=e.message; }
  }
  standby.onclick=()=>standbySetting({enabled:standby.getAttribute('aria-checked')!=='true'});
  document.addEventListener('visibilitychange',()=>{if (document.hidden) {setDemo(false);stopStream();clear();}});
  window.roadView={
    navigate(view) {
      visible=view==='drive';
      if (!visible) {setDemo(false);stopStream();clear();}
      if (view==='controls') standbySetting({});
    },
    update(d,onroad,parked=false) {
      driving=onroad;
      scene.dataset.onroad=String(onroad);
      demoButton.hidden=!parked || !visible || document.hidden;
      const link=$('replay-link');
      if (link) {
        link.hidden=demoButton.hidden;
        if (!secure) link.href='https://'+location.hostname+':8443/replay';
      }
      if (!demoButton.hidden) {
        parkedAt=performance.now();
        if (openDemo) {openDemo=false;setDemo(true);}
        if (demo) return;
      } else {
        if (onroad) openDemo=false;
        setDemo(false);
      }
      if (!visible || !onroad || document.hidden) {
        previous=target=null;
        stopStream(); clear();
        note(video?'Waiting for an active drive':'');
        return;
      }
      if (!d?.road) {
        previous=target=null;
        if (video) camera();
        else {clear();note('Waiting for road telemetry');}
        return;
      }
      const now=performance.now();
      if (lastSample!==d.road.frame || !target) {
        previous=now-received<600?target:null;
        received=now;
        lastSample=d.road.frame;
        target=d;
        if (!video) note('');
      }
      if (video) camera();
      else if (!raf) raf=requestAnimationFrame(animate);
    }
  };
})();
