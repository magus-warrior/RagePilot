'use strict';
// World coordinates are metres forward and right of the vehicle.
(() => {
  const canvas=document.getElementById('road-view');
  if (!canvas) return;
  const ctx=canvas.getContext('2d'), scene=canvas.parentElement;
  const wheel=document.querySelector('.signals svg');
  const clamp=(n,a,b)=>Math.max(a,Math.min(n,b));
  let previous, previousReceived=0, target, received=0, frameTime=0, raf=0;
  const reduced=matchMedia('(prefers-reduced-motion: reduce)');
  const hud=window.roadHud, layers=hud?.options;
  const {draw,blend,overlay}=window.roadRenderer(canvas,hud);
  const inset=document.getElementById('road-inset');
  const split=inset && window.roadRenderer(inset,hud);
  const $=id=>document.getElementById(id);
  let noticeUntil=0;
  const note=text=>{ if (!text && performance.now()<noticeUntil) return; if ($('view-note').textContent!==text) $('view-note').textContent=text; };
  let driving=false, visible=false, video=false, stream=null, lastImage=0, lastSample=0;
  const screenless=document.body.hasAttribute('data-screenless');
  const wideButton=$('wide-view');
  let wide=false;
  let previewReady=false, encoderReady=false, wantCamera=false, autoOpened=false;
  let lastDemo=0, currentHealth=null, metric=false;
  const canStream=()=>screenless?(previewReady || encoderReady):driving;
  const secure=location.protocol==='https:' && location.port==='8443';
  function stopStream() {
    if (stream) stream.abort();
    stream=null;
    lastImage=0;
  }
  function clear() {
    canvas.hidden=true;
    inset.hidden=true;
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
  let splitTime=0;
  let demo=false, demoStart=0, parkedAt=-Infinity, openDemo=location.search==='?demo=1';
  function setDemo(enabled) {
    if (demo===enabled) return;
    demo=enabled;
    demoButton.textContent=demo?'■ Stop demo · Simulated':'▶ 3D Demo';
    demoButton.setAttribute('aria-pressed',String(demo));
    clear();
    hud.update(null,currentHealth,metric,demo);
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
      const sample=demoSample((now-demoStart)/1000);
      draw(sample,reduced.matches?0:clamp((now-frameTime)/1000,0,.08));
      if (now-lastDemo>160) {hud.display(sample);lastDemo=now;}
      frameTime=now;
      raf=requestAnimationFrame(animate);
      return;
    }
    if (video && !target) {inset.hidden=true;return;}
    if (!visible || document.hidden || !driving || !target) return clear();
    if (video) {
      // The inset has its own clock. Never clear the live camera for a stale model.
      if (now-received>500 || inset.hidden || !inset.clientWidth) {
        inset.hidden=true;
        splitTime=0;
        return;
      }
      if (now-splitTime>=32) {
        const dt=splitTime?clamp((now-splitTime)/1000,0,.08):0;
        split.draw(blend(previous,now-received>350?{...target,traffic:[]}:target,reduced.matches?1:clamp((now-received)/190,0,1)),reduced.matches?0:dt);
        splitTime=now;
      }
      raf=requestAnimationFrame(animate);
      return;
    }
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
  function image(frame, synced) {
    if (!video || !canStream() || !visible || document.hidden) return;
    canvas.hidden=false;
    scene.dataset.live='true';
    // Draw on an enlarged canvas so projected lines stay sharp on high-DPI phones.
    const width=frame.displayWidth || frame.width, height=frame.displayHeight || frame.height;
    const scale=canvas.clientWidth>width*.8?2:1;
    const w=scale*width,h=scale*height;
    if (canvas.width!==w || canvas.height!==h) { canvas.width=w; canvas.height=h; }

    ctx.setTransform(1,0,0,1,0,0);
    ctx.drawImage(frame,0,0,w,h);
    lastImage=performance.now();
    if (wide) return note('Wide camera');
    if (previewReady) return note('Preview · Driving model off');
    if (lastImage-received>500) inset.hidden=true;
    if (hud.path()==='off' && !layers.lanes && !layers.edges && !layers.lead) return note('');
    if (!target || lastImage-received>500) return note('Camera · waiting for road telemetry');
    if (synced && lastImage-synced.time<=500 && Math.abs(frame.timestamp-synced.data.road.frame)<=5 && synced.data.road.pose) {
      note('');
      overlay({...target,...synced.data},w,h);
      return;
    }
    // Video can arrive behind the newest telemetry on a separate connection.
    const gap=sample=>Math.abs(frame.timestamp-sample.road.frame);
    const matched=previous && lastImage-previousReceived<=500 && gap(previous)<gap(target)?previous:target;
    if (!matched.road.pose) return note('Camera · waiting for calibration');
    if (gap(matched)>5) return note('Camera · waiting for synchronized telemetry');
    note('');
    overlay(matched,w,h);
  }
  function fallback(message) {
    wantCamera=false;
    choose(false);
    noticeUntil=performance.now()+4500;
    note(message);
  }
  async function camera() {
    if (stream || !video || !visible || document.hidden || !canStream()) return;
    const controller=stream=new AbortController();
    const {signal}=controller;
    const pane=screenless && !wide && $('apex-analysis');
    const apex=pane && window.apexVision?.(pane.querySelector('canvas'));
    let clock, clockTimer;
    // Clock sample is generated after the phone starts its request. Using
    // request start bounds result age conservatively even on a slow network.
    async function calibrate() {
      const start=performance.now();
      try {
        const res=await fetch('/road/clock',{signal,method:'HEAD',headers:{'X-Apex-Vision':'1'},cache:'no-store'});
        const ns=res.headers.get('X-Apex-Time');
        if (signal.aborted) return;
        if (res.ok && /^[1-9][0-9]{0,19}$/.test(ns)) clock={start,ns:BigInt(ns)};
        else { clock=null; apex.clear(); }
      } catch { if (!signal.aborted) { clock=null; apex.clear(); } }
    }
    if (apex) {
      signal.addEventListener('abort',()=>{clearInterval(clockTimer);apex.clear();},{once:true});
      calibrate();
      clockTimer=setInterval(calibrate,15000);
    }
    let decoder, buffer=new Uint8Array(0), sync=false;
    lastImage=performance.now();
    note(wide?'Connecting to wide camera…':'Connecting to road camera…');
    const timeout=setInterval(()=>{
      if (!signal.aborted && performance.now()-lastImage>(sync?750:5200)) fallback('Camera timed out · 3D selected');
    },300);
    try {
      const url=wide?'/road/drive?camera=wide':screenless && driving?'/road/drive':'/road/live';
      const headers=screenless && driving && !wide?{'X-Road-Overlay':'1'}:{};
      if (apex) headers['X-Apex-Vision']='1';
      // The previous stream releases its single-client lock on the next write.
      let res;
      for (let attempt=0; ; attempt++) {
        res=await fetch(url,{method:'POST',headers,signal,cache:'no-store'});
        if (signal.aborted) return;
        if (res.status!==409 || !encoderReady || attempt>=6) break;
        await res.body?.cancel();
        await new Promise(resolve=>setTimeout(resolve,150));
      }
      if (screenless && !res.ok) {
        const detail=await res.json().catch(()=>null);
        if (!signal.aborted) fallback(detail?.error || 'Camera unavailable');
        return;
      }
      if (res.status===403) return fallback('Pair this phone in Cruise first');
      if (!res.ok) throw Error();
      const overlays=new Map(), text=new TextDecoder();
      if (!wide) decoder=new VideoDecoder({
        output(frame) { try { if (!signal.aborted) {
          image(frame,overlays.get(frame.timestamp));
          if (apex) { try { apex.remember(frame); } catch { apex.clear(); } }
        } } finally { overlays.delete(frame.timestamp); frame.close(); } },
        error() { if (!signal.aborted) fallback('H.264 playback unavailable · 3D selected'); }
      });
      decoder?.configure({codec:'avc1.64001f',optimizeForLatency:true});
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
          if (wide) {
            if (key!==3) throw Error();
            const bitmap=await createImageBitmap(new Blob([buffer.subarray(9,9+size)],{type:'image/jpeg'}));
            try { if (!signal.aborted) { image(bitmap); sync=true; } } finally { bitmap.close(); }
            if (signal.aborted) return;
          } else if (key===4) {
            if (apex && !signal.aborted) {
              try {
                if (!clock || performance.now()-clock.start>30000 || size>25600) throw Error();
                const m=JSON.parse(text.decode(buffer.subarray(9,9+size)));
                const elapsed=Math.ceil((performance.now()-clock.start)*1000)+5000;
                const age=stamp=>elapsed+Number((clock.ns-BigInt(stamp))/1000n);
                m.age_us=Math.max(m.age_us,age(m.timestamp_eof_ns));
                m.result_age_us=Math.max(m.result_age_us,age(m.result.timestamp_eof_ns));
                if (apex.metadata(id,m)) pane.querySelector('span').textContent='Apex Vision · '+(m.link==='usb'?'USB':'Wi-Fi');
              } catch { apex.clear(); }
            }
          } else if (key===2) {
            const data=JSON.parse(text.decode(buffer.subarray(9,9+size)));
            overlays.set(id,{data,time:performance.now()});
            if (overlays.size>8) overlays.delete(overlays.keys().next().value);
          } else if (key>1 || decoder.decodeQueueSize>4) {sync=false; if (apex) apex.clear();}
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
      clearInterval(clockTimer);
      if (apex && !signal.aborted) apex.clear();
      if (decoder && decoder.state!=='closed') decoder.close();
    }
  }
  function choose(useVideo,useWide=false) {
    noticeUntil=0;
    if (useVideo && screenless && !canStream()) return note(driving?'Waiting for onroad encoder':'Waiting for camera');
    if (useVideo && !screenless && !secure) { location.href='https://'+location.hostname+':8443/#drive'; return; }
    if (useVideo && !useWide && !window.VideoDecoder) return fallback('Camera needs a browser supporting WebCodecs');
    if (video!==useVideo || wide!==useWide) {stopStream();clear();}
    wide=useWide;
    wideButton?.setAttribute('aria-pressed',String(wide));
    video=useVideo;
    scene.dataset.preview=String(previewReady && video);
    $('video-view').textContent=previewReady && video?'Stop':'Camera';
    scene.dataset.video=String(video);
    $('graphics').setAttribute('aria-pressed',String(!video));
    $('video-view').setAttribute('aria-pressed',String(video && !wide));
    note(screenless || driving?'':'Waiting for an active drive');
    if (video) camera();
    if (!video && driving && !raf && target) raf=requestAnimationFrame(animate);
  }
  $('graphics').onclick=()=>{wantCamera=false;setDemo(false);choose(false);};
  $('video-view').onclick=()=>{
    setDemo(false);
    wantCamera=!video || wide;
    choose(wantCamera);
  };
  if (wideButton) wideButton.onclick=()=>{
    if (!encoderReady) return;
    setDemo(false);
    wantCamera=true;
    choose(true,!wide);
  };
  const standby=$('standby');
  async function standbySetting(body) {
    standby.disabled=true;
    if (!secure || screenless) return;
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
  function leaveView() {
    setDemo(false);
    previous=target=null;
    wantCamera=false;
    if (screenless && video) choose(false);
    stopStream();
    clear();
  }
  // A rotation or toolbar resize may change the canvas dimensions between
  // telemetry updates. Never redraw a stale observation.
  if (window.ResizeObserver) {
    const resize=new ResizeObserver(()=>{
      if (!visible || document.hidden || !video || inset.hidden || !target || performance.now()-received>500) return;
      if (inset.clientWidth) split.draw(target,0);
    });
    resize.observe(inset);
  }
  document.addEventListener('visibilitychange',()=>{if (document.hidden) leaveView();});
  window.addEventListener('pagehide',leaveView);
  window.roadView={
    navigate(view) {
      visible=view==='drive';
      if (!visible) {hud.focus(false);leaveView();}
      else hud.orientation();
      if (view==='controls') standbySetting({});
    },
    update(d,onroad,parked=false,h=null,isMetric=false) {
      currentHealth=h;
      metric=isMetric;
      const wasPreview=previewReady;
      driving=onroad;
      previewReady=screenless && parked && !onroad;
      encoderReady=screenless && onroad && h?.camera===true;
      if (wideButton) wideButton.hidden=!encoderReady;
      if (screenless && video && (!canStream() || wasPreview!==previewReady)) {
        if (!wasPreview) wantCamera=false;
        choose(false);
      }
      if (parked) {autoOpened=false;wantCamera=false;}
      if (visible && !document.hidden && onroad && !autoOpened) {
        autoOpened=true;
        if (layers.focus) hud.focus(true);
        wantCamera ||= layers.camera && (screenless || secure);
      }
      scene.dataset.onroad=String(onroad);
      demoButton.hidden=!parked || !visible || document.hidden;
      const link=$('replay-link');
      if (link) {
        link.hidden=screenless || demoButton.hidden;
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
      hud.update(d,h,metric);
      if (visible && !document.hidden && onroad && wantCamera && canStream() && !video) choose(true);
      if (previewReady && video && visible && !document.hidden) {
        camera();
        return;
      }
      if (!visible || !onroad || document.hidden) {
        previous=target=null;
        stopStream(); clear();
        note(video?'Waiting for an active drive':'');
        return;
      }
      inset.hidden=!(layers.dual && video && !wide && d?.road);
      if (!d?.road) {
        previous=target=null;
        if (video) camera();
        else {clear();note('Waiting for road telemetry');}
        return;
      }
      const now=performance.now();
      if (lastSample!==d.road.frame || !target) {
        previous=now-received<600?target:null;
        previousReceived=received;
        received=now;
        lastSample=d.road.frame;
        target=d;
        if (!video) note('');
      }
      if (now-received>500) inset.hidden=true;
      if (video) camera();
      if (!raf && (!video || (!inset.hidden && inset.clientWidth))) raf=requestAnimationFrame(animate);
    }
  };
})();
