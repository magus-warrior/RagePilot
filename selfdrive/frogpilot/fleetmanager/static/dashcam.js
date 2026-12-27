'use strict';
const $ = id => document.getElementById(id);
const notice = text => $('notice').textContent = text;
const stamp = t => new Date(t*1000).toLocaleString();
const duration = s => new Date(s*1000).toISOString().slice(11,19);
async function api(action, data={}) {
  const res = await fetch('/dashcam',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({action,...data})});
  if (res.status===403) throw Error('Pair this phone in the HTTPS cockpit.');
  if (action==='preview' && res.ok) return res.blob();
  const value = await res.json();
  if (!res.ok) throw Error(value.error);
  return value;
}
function bind(button, fn) {
  button.onclick = async () => {
    button.disabled=true;
    notice('');
    try { await fn(); } catch(e) { notice(e.message); }
    finally { button.disabled=false; }
  };
}
function keys(cfg) {
  const inputs = [...document.querySelectorAll('[data-key]')];
  for (const field of inputs) {
    const saved = cfg.configured.includes(field.dataset.key);
    field.placeholder=saved?'Configured':'Not configured';
    if (saved) {
      const clear=document.createElement('input');
      clear.type='checkbox';
      clear.onchange=()=>field.disabled=clear.checked;
      field.parentNode.after(clear,' Clear saved value');
    }
  }
  bind($('saveKeys'),async()=>{
    const values={};
    for (const field of inputs) {
      if (field.disabled || field.value.trim()) values[field.dataset.key]=field.disabled?'':field.value.trim();
    }
    await api('keys',{values});
    location.reload();
  });
}
let runs;
function range() {
  $('player').pause();
  $('player').hidden=true;
  $('from').textContent=duration(+$('start').value);
  $('to').textContent=duration(+$('end').value);
}
function last() {
  const seconds=Math.floor(runs.get($('run').value).frames/20);
  $('start').max=seconds-1;
  $('end').max=seconds;
  $('end').value=seconds;
  $('start').value=Math.max(0,seconds-30);
  range();
}
function showClip(clip, open) {
  const box=document.createElement('details');
  const title=document.createElement('summary');
  title.textContent=stamp(clip.time)+(clip.queued?' · Queued for '+clip.queued:clip.sent?' · Uploaded':' · Local');
  box.append(title);
  const video=document.createElement('video');
  video.controls=true; video.playsInline=true; video.preload='none';
  video.src='/dashcam/video/'+clip.name;
  const download=document.createElement('a');
  download.href=video.src+'?download'; download.textContent='Download MP4';
  const actions=document.createElement('p');
  actions.className='row';
  box.append(video,download,actions);
  function add(label, action, target) {
    const button=document.createElement('button');
    button.textContent=label;
    bind(button,async()=>{
      if (!confirm(action==='upload'?'Upload this clip to '+label+' over the current connection, even if metered?':label+'?')) return;
      await api(action,{name:clip.name,target});
      await refresh(clip.name);
    });
    actions.append(button);
  }
  if (clip.queued) add('Cancel queued upload','cancel');
  else {
    add('Google Drive','upload','drive'); add('Custom URL','upload','custom'); add('Delete clip','delete');
  }
  box.open=open;
  $('clips').append(box);
}
async function refresh(selected) {
  const {parts,clips,status,free}=await api('list');
  runs=new Map();
  let total=0;
  for (const part of parts) {
    if (!runs.has(part.run)) runs.set(part.run,{first:part.id,start:part.start,frames:0});
    runs.get(part.run).frames+=part.frames;
    total+=part.frames;
  }
  $('summary').textContent='Main road · '+duration(total/20)+' recorded · '+(free/2**30).toFixed(1)+' GiB free';
  $('run').replaceChildren();
  for (const [id,r] of [...runs].reverse()) {
    if (r.frames>=20) $('run').add(new Option(stamp(r.start)+' · '+duration(r.frames/20),id));
  }
  $('edit').hidden=!$('run').length;
  $('empty').hidden=!!$('run').length;
  if ($('run').length) last();
  $('status').textContent=status.message?stamp(status.time)+' · '+status.message:clips.length?'':'No saved clips.';
  $('clips').replaceChildren();
  for (const clip of clips.sort((a,b)=>b.time-a.time)) showClip(clip,clip.name===selected);
}
async function init() {
  const cfg=await api('state');
  if ($('saveKeys')) return keys(cfg);
  for (const [id,name] of Object.entries(cfg.networks)) $('wifi').add(new Option(name+(cfg.active[id]?' · Connected':''),id));
  for (const id of ['minutes','wifi','target']) $(id).value=cfg[id];
  bind($('apply'),async()=>{
    await api('settings',{minutes:+$('minutes').value,wifi:$('wifi').value,target:$('target').value});
    notice('Settings saved.');
  });
  $('run').onchange=last;
  $('last').onclick=last;
  $('start').oninput=$('end').oninput=range;
  bind($('refresh'),()=>refresh());
  bind($('preview'),async()=>{
    const run=$('run').value,start=+$('start').value*20,end=+$('end').value*20;
    const blob=await api('preview',{run,first:runs.get(run).first,start,end});
    const player=$('player');
    URL.revokeObjectURL(player.src);
    player.src=URL.createObjectURL(blob);
    player.hidden=false;
    player.onerror=()=>notice('HEVC playback unavailable. Save the clip to download it.');
    await player.play();
  });
  bind($('cut'),async()=>{
    const run=$('run').value,start=+$('start').value*20,end=+$('end').value*20;
    notice('Saving clip…');
    const clip=await api('cut',{run,first:runs.get(run).first,start,end});
    await refresh(clip.name);
    notice('Saved from '+duration(clip.start/20)+' to '+duration(end/20)+'.');
  });
  await refresh();
}
init().catch(e=>notice(e.message));
