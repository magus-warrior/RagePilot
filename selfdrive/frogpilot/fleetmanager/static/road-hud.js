'use strict';
(() => {
  const $=id=>document.getElementById(id);
  const scene=$('road-view').parentElement, dialog=$('display-options');
  const key='ragepilot.display.v1';
  const options={lanes:true,edges:true,lead:true,stats:true,dual:true,focus:false,camera:false,awake:true,style:'auto'};
  let saved;
  try { saved=JSON.parse(localStorage.getItem(key)); } catch {}
  const style=$('path-style');
  if (Array.from(style.options).some(o=>o.value===saved?.style)) options.style=saved.style;
  style.value=options.style;
  style.onchange=()=>{options.style=style.value;save();};
  let wake, pending=false, last, demo=false, deviceStyle={}, metric=false;
  function save() {
    try {localStorage.setItem(key,JSON.stringify(options));} catch {}
    refreshWake();
    display(last);
  }
  for (const [name,id] of Object.entries({lanes:'show-lanes',edges:'show-edges',lead:'show-lead',stats:'show-stats',
                                          dual:'dual-view',focus:'auto-focus',camera:'auto-camera',awake:'keep-awake'})) {
    if (typeof saved?.[name]==='boolean') options[name]=saved[name];
    const box=$(id);
    box.checked=options[name];
    box.onchange=()=>{options[name]=box.checked;save();};
  }
  const landscape=matchMedia('(orientation: landscape) and (max-height: 540px)');
  const screenless=document.body.hasAttribute('data-screenless');
  const drive=$('drive');
  let autoLandscape=false;
  $('dual-view').parentElement.firstChild.textContent='Show 3D with camera';
  $('road-options').onclick=()=>dialog.showModal();
  const expanded=()=>scene.parentElement.classList.contains('road-focus');
  const needsWake=()=>expanded() && options.awake && !document.hidden;
  async function refreshWake() {
    if (!navigator.wakeLock) {
      $('keep-awake').disabled=true;
      $('wake-status').textContent='Screen wake lock is unavailable in this browser.';
      return;
    }
    if (!needsWake()) {
      if (wake) await wake.release().catch(()=>{});
      return;
    }
    if (wake || pending) return;
    pending=true;
    try {
      const lock=await navigator.wakeLock.request('screen');
      wake=lock;
      lock.addEventListener('release',()=>{if (lock===wake) wake=null;});
      if (!needsWake()) await lock.release();
      $('wake-status').textContent='';
    } catch { $('wake-status').textContent='The browser could not keep the screen awake.'; }
    finally {pending=false;}
  }
  function focus(on,automatic=false) {
    autoLandscape=on && automatic;
    scene.parentElement.classList.toggle('road-focus',on);
    document.body.classList.toggle('road-open',on);
    $('focus-road').setAttribute('aria-label',on?'Restore gauges':'Expand road view');
    $('focus-road').setAttribute('aria-pressed',String(on));
    refreshWake();
  }
  // Reuse the same canvases and decoder across rotations. A manually expanded
  // view stays expanded when the phone returns to portrait.
  function orientation() {
    if (!screenless || drive.hidden) return;
    if (landscape.matches && !expanded()) focus(true,true);
    if (!landscape.matches && autoLandscape) focus(false);
  }
  landscape.addEventListener('change',orientation);
  $('focus-road').onclick=()=>focus(!expanded());
  document.addEventListener('keydown',e=>{if (e.key==='Escape' && !dialog.open) focus(false);});
  document.addEventListener('visibilitychange',refreshWake);
  function text(id,value) {
    if ($(id).textContent!==value) $(id).textContent=value;
  }
  const num=(v,k=1,unit='')=>Number.isFinite(v)?Math.round(v*k)+unit:'—';
  function display(d) {
    last=d;
    const scale=metric?3.6:2.236936;
    text('hud-speed',num(d?.speed,scale));
    text('hud-unit',metric?'km/h':'mph');
    text('hud-max',num(d?.cruise,scale));
    $('sign').hidden=!(d?.limit>0);
    text('hud-sign',num(d?.limit,scale));
    $('hud-gap').parentElement.hidden=!(options.lead && d?.gap>0);
    text('hud-gap',num(d?.gap,metric?1:3.28084,metric?' m':' ft'));
    text('hud-time',d?.speed>1 && d.gap>0?(d.gap/d.speed).toFixed(1)+' s':'');
    $('hud-lanes').hidden=!options.stats || !d?.road;
    text('hud-left','L '+num(d?.left,100,'%'));
    text('hud-right','R '+num(d?.right,100,'%'));
    text('hud-offset',Number.isFinite(d?.offset)?num(Math.abs(d.offset),100,' cm')+(Math.abs(d.offset)<.005?'':d.offset>0?' left':' right'):'—');
    $('indicators').hidden=!(d?.blinkers?.some(Boolean) || d?.blindspots?.some(Boolean));
    ['turn-left','turn-right'].forEach((id,i)=>{
      const blind=d?.blindspots?.[i];
      $(id).hidden=!(blind || d?.blinkers?.[i]);
      $(id).classList.toggle('blind',!!blind);
      text(id,(i?'→':'←')+(blind?' !':''));
      $(id).setAttribute('aria-label',(i?'Right':'Left')+(blind?' blind spot':' turn signal'));
    });
    scene.dataset.stats=String(options.stats);
  }
  function update(d,h,isMetric,simulated=false) {
    metric=isMetric;
    demo=simulated;
    deviceStyle=h?.screen_style || deviceStyle;
    scene.dataset.demo=String(demo);
    // The permanent mode indicator belongs in the status bar. It must not
    // mask a stopped process or repeatedly dismiss the options dialog.
    const status=h?.observer && h.started && h.alert==='Dashcam Mode';
    const alert=status?'':h?.alert;
    const message=demo?'':!h?.fresh?'Connection lost':alert || (h.stopped?.length?'Stopped · '+h.stopped.join(', '):'');
    $('road-alert').hidden=!message;
    text('road-alert',message);
    if (message && dialog.open) dialog.close();
    display(d);
  }
  window.roadHud={options,focus,orientation,update,display,
    path:()=>options.style==='auto'?deviceStyle.path || 'classic':options.style,
    width:()=>deviceStyle.width || .9};
})();
