'use strict';
// World coordinates are metres forward and right of the vehicle.
(() => {
  const canvas=document.getElementById('road-view');
  if (!canvas) return;
  const ctx=canvas.getContext('2d'), scene=canvas.parentElement;
  const wheel=document.querySelector('.signals svg');
  const clamp=(n,a,b)=>Math.max(a,Math.min(n,b));
  const mix=(a,b,t)=>a+(b-a)*t;
  const valid=Number.isFinite;
  let previous, target, received=0, frameTime=0, distance=0, raf=0, cameraOffset=0;
  const reduced=matchMedia('(prefers-reduced-motion: reduce)');
  function project(x,y,z=0) {
    const scale=660/(9+x);
    return [320+(y-cameraOffset)*scale,64+(3.45-z)*scale];
  }
  function shape(color,points,opacity=1) {
    ctx.globalAlpha=opacity;
    ctx.fillStyle=color;
    ctx.beginPath();
    for (const p of points) ctx.lineTo(...p);
    ctx.closePath();
    ctx.fill();
    ctx.globalAlpha=1;
  }
  function fade(y1,y2,a,b) {
    const g=ctx.createLinearGradient(0,y1,0,y2);
    g.addColorStop(0,a); g.addColorStop(1,b);
    return g;
  }
  function strip(points,half,color,opacity=1) {
    if (points.length<2) return;
    const edge=sign=>points.map(([x,y])=>project(x,y+sign*half));
    shape(color,edge(-1).concat(edge(1).reverse()),opacity);
  }
  function vehicle(x,y,lead) {
    const p=(dx,dy,z)=>project(x+dx,y+dy,z);
    const paint=lead?'#889eca':'#b6ddff';
    const flank=lead?'#364266':'#446390';
    const panel=(color,...pts)=>shape(color,pts.map(v=>p(...v)));
    shape('#030719',[p(-.22,-1,0),p(4.6,-1,0),p(4.6,1,0),p(-.22,1,0)],.8);
    for (const sign of [-1,1]) {
      const s=(dx,dy,z)=>[dx,dy*sign,z];
      panel('#060c18',s(.1,.93,0),s(.1,.68,0),s(.1,.68,.45),s(.1,.93,.45));
      panel(flank,s(0,.91,.22),s(4.5,.9,.25),s(4.3,.88,.84),s(.4,.92,1));
      panel('#15223b',s(.45,.9,1),s(1.45,.69,1.46),s(3,.65,1.46),s(3.94,.87,.93));
      panel(paint,s(2.4,.94,1),s(2.4,1.07,1),s(2.55,1.07,1.09),s(2.55,.88,1.09));
    }
    panel(paint,[.3,-.92,.9],[1.48,-.69,1.49],[3,-.68,1.49],[3,.68,1.49],[1.48,.69,1.49],[.3,.92,.9]);
    panel('#101d37',[.58,-.79,1],[1.45,-.65,1.45],[1.45,.65,1.45],[.58,.79,1]);
    panel(flank,[0,-.91,.86],[0,-.91,.37],[0,-.74,.18],[0,.74,.18],[0,.91,.37],[0,.91,.86]);
    panel(paint,[0,-.91,.86],[.58,-.9,1.02],[.58,.9,1.02],[0,.91,.86]);
    panel('#122037',[0,-.86,.83],[0,-.64,.58],[0,.64,.58],[0,.86,.83]);
    panel('#8094b6',[0,-.19,.54],[0,.19,.54],[0,.19,.38],[0,-.19,.38]);
    ctx.shadowColor='#ff244f'; ctx.shadowBlur=9;
    for (const s of [-1,1]) panel('#ff506b',[0,s*.89,.83],[0,s*.31,.75],[0,s*.25,.68],[0,s*.84,.71]);
    ctx.shadowBlur=0;
  }
  function blend(a,b,t) {
    if (!a || t>=1) return b;
    const interpolate=(p,q)=>q.map(([x,y,z],i)=>p[i]?[mix(p[i][0],x,t),mix(p[i][1],y,t),z]:[x,y,z]);
    const out={...b,road:{...b.road,lines:b.road.lines.map((l,i)=>interpolate(a.road.lines[i],l)),path:interpolate(a.road.path,b.road.path)}};
    for (const k of ['offset','left','right','speed','angle','gap','lead_right']) {
      if ((k==='gap'||k==='lead_right') && (a.lead_track!==b.lead_track || Math.abs(a.gap-b.gap)>10)) continue;
      if (valid(a[k]) && valid(b[k])) out[k]=mix(a[k],b[k],t);
    }
    return out;
  }
  function draw(d,dt) {
    const width=Math.min(1400,Math.round(canvas.clientWidth*Math.min(2,devicePixelRatio)));
    const height=Math.min(900,Math.round(canvas.clientHeight*Math.min(2,devicePixelRatio)));
    if (!width || !height) return;
    if (canvas.width!==width || canvas.height!==height) { canvas.width=width; canvas.height=height; }
    const scale=Math.min(width/560,height/330);
    ctx.setTransform(scale,0,0,height/360,width/2-320*scale,0);
    ctx.clearRect(-2000,0,4640,360);
    cameraOffset=clamp((d.offset||0)*.65,-1,1);
    distance=(distance+dt*Math.max(0,d.speed||0))%6;
    ctx.fillStyle=fade(0,76,'#0c162b00','#34527c');
    ctx.fillRect(-2000,0,4640,77);
    ctx.fillStyle=fade(76,360,'#22395b','#080e1d');
    ctx.fillRect(-2000,76,4640,284);
    for (let x=60-distance;x>-1;x-=6) {
      shape('#96c2f8',[project(x,-15),project(x,15),project(x+.075,15),project(x+.075,-15)],.17);
    }
    const {lines,path}=d.road;
    const forward=points=>points.map(([x,y])=>[x+3.7,y]);
    const pathColor=d.lateral?'#53e7ff':'#95a5c7';
    strip(forward(path),.86,pathColor,.19);
    strip(forward(path),.045,pathColor,.9);
    lines.forEach((line,i)=>{
      const prob=i?d.right:d.left;
      if (!valid(prob) || prob<.15 || !line.length) return;
      const points=[[-1,line[0][1]],...forward(line)];
      const color=i?'#c4a1ff':'#65edff';
      strip(points,.14,color,.16*prob);
      strip(points,.055,color,clamp(prob,0,1));
    });
    if (d.gap>0 && d.gap<110 && valid(d.lead_right)) vehicle(d.gap+4.5,d.lead_right,true);
    vehicle(0,0,false);
    if (wheel) wheel.style.transform='rotate('+(-(d.angle||0))+'deg)';
  }

  const $=id=>document.getElementById(id);
  let noticeUntil=0;
  const note=text=>{ if (!text && performance.now()<noticeUntil) return; if ($('view-note').textContent!==text) $('view-note').textContent=text; };
  let driving=false, visible=false, video=false, stream=null, lastImage=0, lastSample=0;
  const screenless=document.body.hasAttribute('data-screenless');
  let previewReady=false;
  const canStream=()=>screenless?previewReady:driving;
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
  function demoSample(t) {
    const offset=.48*Math.sin(t*.85), bend=.005*Math.sin(.54*t+.7);
    const gap=19+11*Math.cos(t*.63);
    const line=(side)=>Array.from({length:24},(_,i)=>{
      const x=i*i*.15;
      return [x,bend*x*x+side+(side?offset:offset*(1-Math.exp(-x/12)))];
    });
    return {road:{lines:[line(-1.8),line(1.8)],path:line(0)},offset,angle:-2000*bend,
            speed:18+4*Math.sin(t*.63),left:.95,right:.97,lateral:true,gap,lead_right:bend*gap*gap+offset};
  }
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
      draw(blend(previous,target,reduced.matches?1:clamp((now-received)/190,0,1)),reduced.matches?0:dt);
    }
    raf=requestAnimationFrame(animate);
  }
  // Match the narrow camera's calibrated projection. The model's lane z
  // already includes camera height. Position z is relative to the vehicle.
  function overlay(d,w,h) {
    const [roll,pitch,yaw,height]=d.road.pose;
    const [sr,sp,sy]=[roll,pitch,yaw].map(Math.sin), [cr,cp,cy]=[roll,pitch,yaw].map(Math.cos);
    function pixel(x,y,z) {
      const a=cr*y-sr*z, b=sr*y+cr*z, c=cp*x+sp*b;
      const depth=cy*c-sy*a;
      if (depth<1) return null;
      return [w*(.5+2648/1928*(sy*c+cy*a)/depth),h*(.5+2648/1208*(cp*b-sp*x)/depth)];
    }
    function ribbon(line,width,zoff,color,alpha) {
      const left=[],right=[];
      for (const [x,y,z] of line) {
        if (x<2 || !valid(z)) continue;
        const a=pixel(x,y-width,z+zoff), b=pixel(x,y+width,z+zoff);
        if (a && b) {left.push(a);right.push(b);}
      }
      if (left.length>=2) shape(color,left.concat(right.reverse()),alpha);
    }
    ribbon(d.road.path,.85,height,d.lateral?'#39dcff':'#b0c3dd',.32);
    d.road.lines.forEach((line,i)=>{
      const prob=i?d.right:d.left;
      if (prob>.15) ribbon(line,.045,0,i?'#c4a1ff':'#65edff',prob);
    });
    if (d.gap>2 && valid(d.lead_right)) {
      const p=d.road.path.find(([x])=>x>=d.gap);
      if (!p || !valid(p[2])) return;
      const tip=pixel(d.gap,d.lead_right,p[2]+height-1.65);
      if (!tip) return;
      const [x,y]=tip, r=clamp(w/d.gap*.45,8,42);
      shape('#ffbe63',[[x-r,y-r],[x,y-r*.55],[x+r,y-r],[x,y]]);
    }
  }
  function image(frame) {
    if (!video || !canStream() || !visible || document.hidden) return;
    canvas.hidden=false;
    scene.dataset.live='true';
    const w=frame.displayWidth,h=frame.displayHeight;
    if (canvas.width!==w || canvas.height!==h) { canvas.width=w; canvas.height=h; }
    canvas.style.objectFit='contain';
    ctx.setTransform(1,0,0,1,0,0);
    ctx.drawImage(frame,0,0,w,h);
    lastImage=performance.now();
    if (screenless) return note('Live · Road camera');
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
    if (stream || !video || !visible || document.hidden || !canStream()) return;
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
      if (signal.aborted) return;
      if (screenless && !res.ok) {
        const detail=await res.json().catch(()=>null);
        if (!signal.aborted) fallback(detail?.error || 'Camera unavailable');
        return;
      }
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
    if (useVideo && screenless && !previewReady) return note('Waiting for fresh offroad data');
    if (useVideo && !screenless && !secure) { location.href='https://'+location.hostname+':8443/#drive'; return; }
    if (useVideo && !window.VideoDecoder) return fallback('Camera needs a browser supporting WebCodecs');
    if (video!==useVideo) {stopStream();clear();}
    video=useVideo;
    if (screenless) {
      scene.dataset.preview=String(video);
      $('video-view').textContent=video?'Stop':'Camera';
    }
    canvas.style.objectFit=video?'contain':'fill';
    $('graphics').setAttribute('aria-pressed',String(!video));
    $('video-view').setAttribute('aria-pressed',String(video));
    note(screenless || driving?'':'Waiting for an active drive');
    if (video) camera();
    if (!video && !raf && target) raf=requestAnimationFrame(animate);
  }
  $('graphics').onclick=()=>{setDemo(false);choose(false);};
  $('video-view').onclick=()=>{setDemo(false);choose(!screenless || !video);};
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
  function leaveView() {
    setDemo(false);
    if (screenless && video) choose(false);
    stopStream();
    clear();
  }
  document.addEventListener('visibilitychange',()=>{if (document.hidden) leaveView();});
  window.addEventListener('pagehide',leaveView);
  window.roadView={
    navigate(view) {
      visible=view==='drive';
      if (!visible) leaveView();
      if (view==='controls') standbySetting({});
    },
    update(d,onroad,parked=false) {
      driving=onroad;
      previewReady=screenless && parked && !onroad;
      if (screenless && video && !previewReady) choose(false);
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
