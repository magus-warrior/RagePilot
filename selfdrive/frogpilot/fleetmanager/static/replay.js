'use strict';
(() => {
  const $=id=>document.getElementById(id);
  const renderer=window.replayRenderer, canvas=$('road-view'),ctx=canvas.getContext('2d');
  const seek=$('seek'),video=$('video');
  let mode='overlay', trace, images=[], load=0, running=false, last=0, elapsed=0, animation=0;
  const base=()=>'/replay/'+$('drive').value+'/';
  const time=i=>mode==='overlay'?i*450:trace.samples[i].t*1000;
  function paint(dt=0) {
    if (!trace || mode==='footage') return;
    let i=+seek.value;
    while (i<+seek.max && time(i+1)<=elapsed) i++;
    seek.value=i;
    const paired=mode==='overlay';
    const sample=trace.samples[paired?trace.matched[i]:i];
    if (paired) {
      const image=images[i];
      if (!image) return;
      if(canvas.width!==image.naturalWidth || canvas.height!==image.naturalHeight) {
        canvas.width=image.naturalWidth;canvas.height=image.naturalHeight;
      }
      ctx.setTransform(1,0,0,1,0,0);
      ctx.drawImage(image,0,0);
      if ($('show').checked) renderer.overlay(sample,canvas.width,canvas.height);
      $('position').textContent=(i+1)+' / '+images.length;
    } else {
      const next=trace.samples[i+1];
      const fraction=next?(elapsed-time(i))/Math.max(1,time(i+1)-time(i)):0;
      renderer.draw(next?renderer.blend(sample,next,fraction):sample,dt);
      $('position').textContent=(elapsed/1000).toFixed(1)+' s';
    }
    const fmt=(v,unit,scale=1)=>Number.isFinite(v)?(v*scale).toFixed(1)+unit:'—';
    $('metrics').textContent=fmt(sample.speed,' mph',2.23694)+'  ·  Steering '+fmt(sample.angle,'°')+'  ·  Lead '+fmt(sample.gap,' ft',3.28084);
  }
  function tick(now) {
    const dt=last?Math.min(now-last,100):0;
    last=now;
    elapsed+=dt;
    if (elapsed>time(+seek.max)+(mode==='overlay'?450:50)) {elapsed=0;seek.value=0;}
    paint(dt/1000);
    animation=requestAnimationFrame(tick);
  }
  function play(on) {
    cancelAnimationFrame(animation);
    running=on;
    $('play').textContent=on?'Pause':'Play';
    last=0;
    if (on) animation=requestAnimationFrame(tick);
  }
  function select(name) {
    mode=name;
    play(false);
    video.pause();
    for (const key of ['overlay','trace','footage']) $(key).setAttribute('aria-pressed',String(name===key));
    const film=name==='footage', paired=name==='overlay';
    canvas.hidden=$('controls').hidden=film;
    video.hidden=!film;
    $('compare').hidden=!paired;
    if (film) {
      video.src=base()+'drive.mp4';
      $('info').textContent='Original road video. The recorded 3D trace starts near the end of the full-resolution recording.';
      return;
    }
    if (!trace || !images.length) return;
    $('info').textContent=paired?images.length+' matched frames · '+(images.length/20).toFixed(1)+' s at 9× slow motion. Drag to inspect each frame.':'Recorded speed, steering, lanes and lead distance · real time';
    seek.max=(paired?images.length:trace.samples.length)-1;
    seek.value=elapsed=0;
    paint();
    play(true);
  }
  async function open() {
    const token=++load;
    const path=base();
    play(false);
    video.pause();
    images=[];trace=null;
    canvas.hidden=video.hidden=$('controls').hidden=true;
    $('info').textContent='Loading recorded drive…';
    try {
      const r=await fetch(path+'trace.json');
      if(!r.ok) throw Error();
      const data=await r.json();
      const frames=await Promise.all(data.matched.map(async i=>{
        const image=new Image();
        image.src=path+data.samples[i].road.frame+'.jpg';
        await image.decode();
        return image;
      }));
      if(token!==load) return;
      trace=data;images=frames;select(mode);
    } catch {if(token===load) $('info').textContent='Replay unavailable. Check pairing and reconnect.';}
  }
  for(const name of ['overlay','trace','footage']) $(name).onclick=()=>select(name);
  $('drive').onchange=open;
  $('play').onclick=()=>play(!running);
  seek.oninput=()=>{play(false);elapsed=time(+seek.value);paint();};
  $('show').onchange=()=>paint();
  window.addEventListener('resize',()=>paint());
  document.addEventListener('visibilitychange',()=>{if(document.hidden){play(false);video.pause();}});
  open();
})();
