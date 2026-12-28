'use strict';
window.driveLibrary = function (metric) {
  const $=id=>document.getElementById(id);
  const video=$('recording'), chapter=$('chapter');
  const clock=seconds=>new Date(Math.max(0,seconds)*1000).toISOString().slice(seconds>=3600?11:14,19);
  let session, drive, samples=[], offsets=[], position=0, prepared=false;
  const canvas=$('composition'), stage=window.driveStage(canvas,metric);
  const range=$('drive-time'), player=$('drive-player'), modes=$('drive-modes').children;
  const capture=$('capture-drive'), save=$('save-drive'), share=$('share-drive'), note=$('capture-note');
  let layout='split', frames=[], sceneRequest, animation, callback, recording, clip, timer;
  const canRecord=Boolean(canvas.captureStream && window.MediaRecorder);
  const redraw=(_,metadata)=>{
    if (!drive || video.readyState<2 || !video.videoWidth || video.seeking) return;
    const t=metadata?.mediaTime ?? video.currentTime;
    const d=stage.state(samples,position,frames,t);
    stage.draw(video,layout,d,position+t,$('drive-overlay').checked);
    capture.disabled=!recording && !d.road && layout!=='camera' && layout!=='cockpit';
  };
  function setLayout(value) {
    if (recording || !Array.from(modes).some(b=>b.dataset.layout===value)) return;
    layout=value;
    for (const b of modes) b.setAttribute('aria-pressed',String(b.dataset.layout===value));
    $('overlay-label').hidden=value==='camera' || value==='cockpit';
    const width=value==='stack'?720:1280;
    if (canvas.width!==width) {
      canvas.width=width;
      canvas.height=value==='stack'?1280:720;
    }
    redraw();
  }
  for (const b of modes) b.onclick=()=>{
    setLayout(b.dataset.layout);
    try {localStorage.setItem('driveLayout',layout);} catch {}
  };
  setLayout(layout);
  try {setLayout(localStorage.getItem('driveLayout'));} catch {}
  $('drive-overlay').onchange=redraw;
  function expand(on) {
    player.classList.toggle('expanded',on);
    $('expand-drive').textContent=on?'Close':'Expand';
  }
  $('expand-drive').onclick=()=>expand(!player.classList.contains('expanded'));
  document.addEventListener('keydown',e=>{if (e.key==='Escape') expand(false);});
  function cancelFrame() {
    if (callback!=null) video.cancelVideoFrameCallback(callback);
    if (animation!=null) cancelAnimationFrame(animation);
    callback=animation=null;
  }
  function render(now,metadata) {
    redraw(now,metadata);
    if (video.paused || video.ended || !drive) return;
    if (video.requestVideoFrameCallback) callback=video.requestVideoFrameCallback(render);
    else animation=requestAnimationFrame(render);
  }
  function playback() {
    $('toggle-drive').textContent=video.paused?'Play':'Pause';
    $('start-drive').hidden=!video.paused;
    cancelFrame();
    render();
  }
  video.onplay=playback;
  video.onpause=()=>{stopCapture();playback();};
  video.onloadeddata=video.onseeked=redraw;
  $('toggle-drive').onclick=$('drive-screen').onclick=()=>{
    if (video.paused) video.play().catch(()=>{});
    else video.pause();
  };
  range.oninput=()=>{
    if (video.readyState>=1) video.currentTime=Number(range.value);
  };

  // A user-initiated, silent local recording. Lock output dimensions and
  // stop at pause, chapter boundary or 30 seconds. Never upload the clip.
  capture.hidden=!canRecord;
  function release() {
    if (save.hasAttribute('href')) URL.revokeObjectURL(save.href);
    save.removeAttribute('href');
    share.hidden=save.hidden=true;
    note.textContent='';
    clip=null;
  }
  function stopCapture(discard=false) {
    if (!recording) return;
    if (discard) recording.onstop=null;
    if (recording.state!=='inactive') recording.stop();
    recording.stream.getTracks().forEach(track=>track.stop());
    recording=null;
    clearTimeout(timer);
    capture.setAttribute('aria-pressed','false');
    capture.textContent='Record clip';
    for (const b of modes) b.disabled=false;
    range.disabled=false;
    $('drive-overlay').disabled=false;
  }
  capture.onclick=()=>{
    if (recording) {stopCapture();return;}
    release();
    const parts=[], stamp=drive.run+'-'+Math.floor(position+video.currentTime);
    const {signal}=session;
    let stream;
    try {
      const mimeType=['video/mp4','video/webm;codecs=vp8','video/webm'].find(t=>MediaRecorder.isTypeSupported(t));
      stream=canvas.captureStream(20);
      const rec=new MediaRecorder(stream,{mimeType:mimeType || '',videoBitsPerSecond:6000000});
      rec.ondataavailable=e=>{if (e.data.size) parts.push(e.data);};
      rec.onerror=()=>{
        if (rec===recording) stopCapture(true);
        if (!signal.aborted) note.textContent='Clip failed. Try screen recording in Expand.';
      };
      rec.onstop=()=>{
        if (signal.aborted || recording) return;
        if (!parts.length) {note.textContent='No frames captured.';return;}
        const type=parts[0].type || rec.mimeType;
        const ext=type.startsWith('video/mp4')?'mp4':'webm';
        clip=new File(parts,['RagePilot-'+stamp+'.'+ext],{type:type.split(';')[0]});
        save.href=URL.createObjectURL(clip);
        save.download=clip.name;
        save.hidden=false;
        share.hidden=!navigator.canShare?.({files:[clip]});
        note.textContent='Clip ready · '+ext.toUpperCase()+' · Save before leaving this drive.';
      };
      rec.start();
      recording=rec;
      capture.setAttribute('aria-pressed','true');
      capture.textContent='Stop';
      note.textContent='Recording · Up to 30 seconds or the end of this minute.';
      for (const b of modes) b.disabled=true;
      range.disabled=$('drive-overlay').disabled=true;
      timer=setTimeout(stopCapture,30000);
      redraw();
      video.play().catch(()=>{if (recording===rec) rec.onerror();});
    } catch {
      stream?.getTracks().forEach(track=>track.stop());
      stopCapture(true);
      note.textContent='Clip capture unavailable. Try screen recording in Expand.';
    }
  };
  share.onclick=()=>navigator.share({files:[clip]}).catch(()=>{});
  async function loadScene(part) {
    if (!Number.isFinite(part.scene)) return;
    sceneRequest=new AbortController();
    const {signal}=sceneRequest;
    try {
      const res=await fetch('/ragepilot/drives/'+drive.run+'/trace?scene='+part.id,{signal,cache:'no-store'});
      if (!res.ok) return;
      const data=await res.json();
      if (signal.aborted) return;
      frames=data.frames || [];
      redraw();
    } catch {}
  }
  function clearVideo() {
    stopCapture();
    cancelFrame();
    sceneRequest?.abort();
    frames=[];
    canvas.width=canvas.width;
    capture.disabled=true;
    range.value=0;
    $('toggle-drive').textContent='Play';
    $('start-drive').hidden=false;
    video.onloadedmetadata=video.onerror=video.oncanplay=video.onwaiting=null;
    video.pause();
    prepared=false;
    video.removeAttribute('src');
    video.load();
    $('download-part').hidden=true;
    $('download-part').removeAttribute('href');
    $('reading').textContent='';
  }
  function close() {
    session?.abort();
    stopCapture(true);
    release();
    expand(false);
    clearVideo();
    drive=null;
    samples=[];
    $('library').hidden=true;
    $('events').replaceChildren();
    $('recordings').replaceChildren();
    $('drive-highlights').replaceChildren();
    $('sample-downloads').replaceChildren();
  }
  function readout() {
    if (!drive) return;
    const t=position+video.currentTime;
    const row=stage.sample(samples,t);
    range.value=video.currentTime;
    range.setAttribute('aria-valuetext',clock(t));
    const info=[clock(t)+' / '+clock(drive.seconds)];
    if (row && Math.abs(t-row[0])<.23) {
      const [,speed,angle,pressed,state]=row;
      if (Number.isFinite(speed)) info.push(Math.round(speed*(metric()?3.6:2.23694))+(metric()?' km/h':' mph'));
      if (Number.isFinite(angle)) info.push('Wheel '+angle.toFixed(1)+'°');
      if (state && state!=='off') info.push(({preLaneChange:'Waiting',laneChangeStarting:'Starting',laneChangeFinishing:'Finishing'})[state] || state);
      if (pressed) info.push('Driver input');
    }
    $('reading').textContent=info.join(' · ');
  }
  const mediaUrl=part=>'/ragepilot/drives/'+drive.run+'/'+part.id+'.mp4';
  video.ontimeupdate=()=>{
    readout();
    if (!drive || prepared || video.paused || video.duration-video.currentTime>5 || !Number.isFinite(video.duration)) return;
    const next=drive.parts[chapter.selectedIndex+1];
    if (next) {
      // Prepare the next minute on the device without transferring its video.
      prepared=true;
      fetch(mediaUrl(next),{method:'HEAD',signal:session.signal,cache:'no-store'}).catch(()=>{});
    }
  };
  function play(index,second=0,auto=false) {
    clearVideo();
    const part=drive.parts[index], url=mediaUrl(part), note=$('video-note');
    position=offsets[index];
    range.max=part.seconds;
    chapter.selectedIndex=index;
    $('earlier').disabled=index===0;
    $('later').disabled=index===drive.parts.length-1;
    note.textContent='Loading road video…';
    video.onloadedmetadata=()=>{
      if (second>0) video.currentTime=second;
      note.textContent='';
      readout();
    };
    video.onwaiting=()=>{note.textContent='Buffering…';};
    video.oncanplay=()=>{note.textContent='';};
    video.onerror=()=>{
      if (video.error) note.textContent='Playback unavailable. Refresh Drives or download the HEVC video.';
    };
    $('download-part').href=url;
    $('download-part').download='road-'+part.id+'.mp4';
    $('download-part').hidden=false;
    // Give the player a same-origin URL for native byte ranges. Keep play()
    // inside the tap so mobile browsers preserve the user gesture.
    video.src=url;
    loadScene(part);
    if (auto) video.play().catch(()=>{});
  }
  chapter.onchange=()=>play(chapter.selectedIndex);
  $('earlier').onclick=()=>play(chapter.selectedIndex-1);
  $('later').onclick=()=>play(chapter.selectedIndex+1);
  video.onended=()=>{if (drive && !$('later').disabled) play(chapter.selectedIndex+1,0,true);};
  async function select(item,button) {
    session?.abort();
    stopCapture(true);
    release();
    session=new AbortController();
    const {signal}=session;
    drive=item;
    samples=[];
    for (const b of $('recordings').children) b.setAttribute('aria-pressed',String(b===button));
    $('events').replaceChildren();
    $('trace-note').textContent='Checking for matching telemetry…';
    let t=0;
    offsets=[];
    chapter.replaceChildren();
    $('drive-highlights').replaceChildren();
    $('sample-downloads').replaceChildren();
    for (const p of drive.parts) {
      const i=offsets.length;
      if (Number.isFinite(p.scene) && (!i || p.scene>1 || !Number.isFinite(drive.parts[i-1].scene))) {
        const b=document.createElement('button');
        b.textContent='3D · '+clock(t+p.scene);
        b.onclick=()=>{
          if (layout==='camera') setLayout('split');
          play(i,p.scene,true);
        };
        $('drive-highlights').append(b);
      }
      for (const mode of p.renders || []) {
        const link=document.createElement('a');
        link.href=mediaUrl(p)+'?sample='+mode;
        link.download='RagePilot-'+mode+'.mp4';
        link.textContent='Save '+(mode==='stack'?'Stack':'Split')+' MP4';
        $('sample-downloads').append(link);
      }
      offsets.push(t);
      chapter.add(new Option(clock(t)+' – '+clock(t+p.seconds)));
      t+=p.seconds;
    }
    play(0);
    try {
      const res=await fetch('/ragepilot/drives/'+drive.run+'/trace',{signal,cache:'no-store'});
      if (!res.ok) throw Error();
      const trace=await res.json();
      if (signal.aborted) return;
      samples=trace.samples;
      redraw();
      readout();
      for (const event of trace.events) {
        const b=document.createElement('button');
        b.textContent=clock(event.at)+' '+({L:'Left',R:'Right'}[event.side] || 'Signal');
        b.onclick=()=>{
          const at=Math.max(0,event.at-2);
          const i=offsets.filter(t=>t<=at).length-1;
          if (video.readyState>=1 && !video.error && chapter.selectedIndex===i) {
            stopCapture();
            video.currentTime=at-offsets[i];
            video.play().catch(()=>{});
          } else play(i,at-offsets[i],true);
        };
        $('events').append(b);
      }
      $('trace-note').textContent=!samples.length?'No matching telemetry retained.':trace.events.length?
        'Approximate times. Starts include signaled turns. Tap to play from two seconds earlier.':'No starts in the retained telemetry.';
    } catch {if (!signal.aborted) $('trace-note').textContent='No telemetry available.';}
  }
  async function open() {
    close();
    session=new AbortController();
    const {signal}=session;
    const note=$('library-note');
    note.textContent='Reading recordings…';
    try {
      const res=await fetch('/ragepilot/drives',{signal,cache:'no-store'});
      if (!res.ok) {
        note.textContent=res.status===403?'Open the paired HTTPS browser to see recordings.':res.status===409?
          'Recordings are available offroad.':'Unable to load recordings. Tap Refresh to retry.';
        return;
      }
      const {drives,sign_replay}=await res.json();
      if (signal.aborted) return;
      note.textContent=drives.length?drives.length+' local recordings · '+clock(drives.reduce((sum,d)=>sum+d.seconds,0))+' retained · Newest first':'No local camera recordings yet.';
      if (sign_replay) {
        const link=document.createElement('a');
        link.href='/ragepilot/drives/replay/signs.mp4';
        link.textContent='▶ 3D replay with signs · 1:12';
        link.style.cssText='display:block;color:#75d8ff;padding:12px 0;font-weight:700';
        link.onclick=()=>video.pause();
        note.append(link);
      }
      if (!drives.length) return;
      $('library').hidden=false;
      for (const item of drives) {
        const b=document.createElement('button'), stamp=document.createElement('b'), length=document.createElement('span');
        stamp.textContent=new Date(item.start*1000).toLocaleString([],{month:'short',day:'numeric',hour:'numeric',minute:'2-digit',second:'2-digit'});
        length.textContent=clock(item.seconds);
        b.append(stamp,length);
        b.onclick=()=>{select(item,b);$('trips').scrollTop=0;};
        $('recordings').append(b);
      }
      select(drives[0],$('recordings').firstElementChild);
    } catch {if (!signal.aborted) note.textContent='Check the device connection and tap Refresh.';}
  }
  $('refresh-drives').onclick=open;
  return {open,close};
};
