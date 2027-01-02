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
  // Match the native status colors without inferring Experimental from a saved setting.
  function mode(d) {
    if (d?.experimental === true) return ['Experimental','#da6f25','#ffba81'];
    if (d?.lateral && d.longitudinal === false) return ['Lateral','#0abab5','#64f3eb'];
    if (d?.lateral) return ['Steering','#178644','#62f798'];
    if (d?.longitudinal) return ['Cruise','#178644','#62f798'];
    return ['', '#173349','#b0c3dd'];
  }
  // Each boundary has its own measured confidence. A solid stripe is
  // strong evidence, a broken stripe is marginal, a dotted stripe is weak.
  const grade=(p,floor)=>!Number.isFinite(p)?'unknown':p<(floor??.6)?'weak':p<.8?'fair':'strong';
  const confidence=(p,floor)=>({unknown:'#a5b3c9',weak:'#ff967e',fair:'#ffcd67',strong:'#62f798'})[grade(p,floor)];
  const reason={geometry:'Geometry',width:'Width',changing_width:'Width shift',confirming:'Acquiring',
    low_speed_confirming:'Checking lanes',low_speed_confidence:'Low signal',low_speed_turn:'Turn',
    width_confirming:'Checking width',confirming_width:'Checking width',pending_step:'Steering feedback',sustained_limit:'Steering limit',
    confidence:'Low signal',path_bias:'Path bias',excluded:'Paused',
    faint_lines:'Faint lines',no_room:'Tight lane',ambiguous_width:'Checking width',both_diverge:'Lanes split',
    off_lane:'Off center',turn:'Turn',bend:'Bend',disagreement:'Path differs',lane_step_miss:'Steering feedback',
    feedback:'Steering feedback',invalid_geometry:'Geometry',line_lost:'Line lost'};
  const laneSource=document.createElement('span');
  laneSource.id='lane-source';
  $('hud-offset').after(laneSource);
  const sourceLabels={active:'◆ APEX',acquiring:'APEX acquiring',stale:'Status stale'};
  function updateSource(d=last) {
    const status=!demo && sourceLabels[scene.dataset.apex];
    if (status) return text('lane-source',scene.dataset.apex==='active' && d?.apex_side?'◆ APEX '+d.apex_side[0].toUpperCase():status);
    if (d?.lateral!==true) return text('lane-source',d?.lateral===false?'Manual':'Unavailable');
    const weak=['left','right'].filter(k=>grade(d[k],d.lane_floor)==='weak');
    const seen=weak.length===2?'Weak lanes':weak.length?(weak[0]==='left'?'Weak L':'Weak R'):null;
    // One weak line does not stop Apex. Prefer the reason it reported.
    const fallback=reason[d.lane_reason] || seen;
    text('lane-source',d.mode==='apex' && fallback || (d.steering_source==='model'?'Model':'Lateral'));
  }
  function display(d) {
    const [label,edge,ink]=mode(d);
    scene.style.setProperty('--mode-edge',edge);
    scene.style.setProperty('--mode-ink',ink);
    scene.dataset.assist=label;
    const status=[label,d?.gps_ok===false?'GPS lost':d?.gps_ok===true?'GPS ✓':''].filter(Boolean);
    $('hud-unit').dataset.status=status.join(' · ');
    for (const side of ['left','right']) {
      const color=confidence(d?.[side],d?.lane_floor);
      const level=grade(d?.[side],d?.lane_floor);
      $('hud-'+side).dataset.level=$(side).dataset.level=level;
      $('hud-'+side).setAttribute('aria-label',side+' lane '+level+' '+num(d?.[side],100,'%'));
      $('hud-'+side).style.color=$(side).style.color=color;
    }
    const changing=d?.lane_change && d.lane_change!=='off';
    const side=d?.lane_direction==='left'?0:d?.lane_direction==='right'?1:-1;
    const laneStatus=d?.lane_change==='preLaneChange'?(d.blindspots?.[side]?'Blind spot':'Waiting'):
      d?.lane_change==='laneChangeFinishing'?'Settling':'Changing';
    const floor=d?.lane_floor??.6;
    updateSource(d);
    const offset=!changing && d?.left>=floor && d?.right>=floor && Number.isFinite(d.offset)?d.offset:null;
    const meter=$('hud-offset');
    meter.classList.toggle('tracked',offset!==null);
    meter.style.setProperty('--position',Math.max(3,Math.min(97,50-(offset||0)*100))+'%');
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
    $('hud-lanes').hidden=!options.stats || demo || !(d?.road || Number.isFinite(d?.left) || Number.isFinite(d?.right));
    text('hud-left','L '+num(d?.left,100,'%'));
    text('hud-right','R '+num(d?.right,100,'%'));
    text('hud-offset',changing?laneStatus:offset===null?'—':Math.abs(offset)<.005?'Centered':
      num(Math.abs(offset),100,' cm')+(offset>0?' left':' right'));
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
  window.roadHud={mode,confidence,options,focus,orientation,update,display,updateSource,
    path:()=>options.style==='auto'?deviceStyle.path || 'classic':options.style,
    width:()=>deviceStyle.width || .9};
})();
