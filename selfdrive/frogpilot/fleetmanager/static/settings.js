'use strict';
window.cockpitSettings = function (save) {
  const $=id=>document.getElementById(id);
  function totals(id,stats={},h,metric) {
    const km=stats.km, minutes=Math.floor(stats.minutes);
    const cards=[
      ['Drives',stats.drives ?? '—'],
      ['Distance',Number.isFinite(km)?Math.round(km*(metric?1:.621371)).toLocaleString()+(metric?' km':' mi'):'—'],
      ['Drive time',Number.isFinite(stats.minutes)?Math.floor(minutes/60)+' h '+minutes%60+' m':'—'],
      ['Storage free',h?.fresh && Number.isFinite(h.free_space_percent)?Math.round(h.free_space_percent)+'%':'—']
    ];
    const box=$(id);
    if (!box) return;
    cards.forEach(([label,value],i)=>{
      if (!box.children[i]) {
        const card=document.createElement('div');
        card.append(label,document.createElement('b'));
        box.append(card);
      }
      const b=box.children[i].lastChild;
      if (b.textContent!==String(value)) b.textContent=value;
    });
  }
  function shadowStatus(status) {
    const note=$('pi-review-status');
    if (!note) return;
    const reason={
      off:'Off', waiting_worker:'Waiting for worker', waiting_camera:'Waiting for camera',
      waiting_model:'Waiting for matching prediction', unknown_lead:'Lead data unavailable',
      vehicle:'Waiting for drive data', pedal:'Driver using pedals', lead:'Lead already tracked',
      inactive:'Longitudinal assist inactive', speed:'Outside low-speed range',
      stale:'Data expired', invalid:'Invalid input', order:'Out-of-order frame',
      calibration:'Waiting for calibration', path:'Waiting for path', short:'Path too short',
      outside:'Outside path', searching:'Watching the path', confidence:'Low confidence',
      confirming:'Confirming object', estimate:'Slowdown estimate recorded',
    }[status?.reason] || 'Waiting for status';
    const value=reason+' · Logs only. Never controls the car.';
    if (note.textContent!==value) note.textContent=value;
  }
  function paint(state) {
    const values=state.values, root=$('switches'), shortcuts=$('shortcuts');
    const previous=document.activeElement;
    root.replaceChildren();
    shortcuts.replaceChildren();
    function section(name) {
      const heading=document.createElement('h2'), link=document.createElement('button');
      heading.textContent=link.textContent=name;
      link.onclick=()=>{$('controls').scrollTop+=heading.getBoundingClientRect().top-$('controls').getBoundingClientRect().top-$('saved').offsetHeight-10;};
      root.append(heading);
      shortcuts.append(link);
    }
    function field(key,name,desc,options) {
      if (!(key in values)) return;
      const val=state.queued?.[key] ?? values[key];
      const row=document.createElement('article'), text=document.createElement('div'), title=document.createElement('b'), note=document.createElement('small');
      title.textContent=name;
      if (key==='apex_shadow') note.id='pi-review-status';
      const waiting=state.queued?.[key]!==undefined;
      row.classList.toggle('waiting',waiting);
      note.textContent=waiting?(key==='live_steering_delay'?'Turns '+(val?'on':'off')+' when steering is inactive':'Turns '+(val?'on':'off')+' when you cancel cruise'):desc;
      text.append(title,note);
      row.append(text);
      function action(label,v) {
        const b=document.createElement('button');
        b.dataset.key=key;
        b.textContent=label;
        b.setAttribute('aria-label',name+' '+label);
        b.onclick=()=>{if (v!==val) save(key,v,name);};
        return b;
      }
      if (val==null) row.append('Unavailable');
      else if (Array.isArray(options)) {
        row.classList.add('choice');
        const choices=document.createElement('div');
        choices.className='choices';
        for (const [v,label] of options) {
          const b=action(label,v);
          b.setAttribute('aria-pressed',String(val===v));
          choices.append(b);
        }
        row.append(choices);
      } else if (options) {
        const {min,max,step,unit}=options;
        const controls=document.createElement('div'), n=document.createElement('b');
        controls.className='stepper';
        const digits=step===.01?2:1;
        const shown=v=>(key.startsWith('offset_') && v>0?'+':'')+(step===.01?v.toFixed(digits):v)+(unit==='%'?'':' ')+unit;
        n.textContent=shown(val);
        // Tap as fast as you like. Only the final value is saved.
        let draft=val, settle;
        const move=(label,delta)=>{
          const b=action(label,val);
          b.onclick=()=>{
            draft=Math.min(max,Math.max(min,Number((draft+delta).toFixed(digits))));
            n.textContent=shown(draft);
            clearTimeout(settle);
            settle=setTimeout(()=>{if (draft!==val) save(key,draft,name);},450);
          };
          return b;
        };
        controls.append(move('−',-step),n,move('+',step));
        if (key==='confidence') controls.append(action('Reset 90%',90));
        row.append(controls);
      } else {
        const b=action(val?'On':'Off',!val);
        b.setAttribute('role','switch');
        b.setAttribute('aria-checked',String(val));
        row.append(b);
      }
      root.append(row);
    }
    section('Gas / brake');
    field('apex_shadow','Pi slowdown review','Logs only. Never controls the car.',[['off','Off'],['shadow','Shadow']]);
    shadowStatus(state.shadow);
    field('personality','Driving personality','Following profile.',[['0','Aggressive'],['1','Standard'],['2','Relaxed']]);
    field('aggressive_follow','Aggressive following time','Increase to leave more room behind a moving lead.',{min:1,max:5,step:.01,unit:'s'});
    field('takeoff_style','Takeoff from stop','Saved boost applies when the planner asks to move.',
          [['planner','Planner'],['existing',Number.isFinite(state.boost)?'Saved boost · '+state.boost.toFixed(2)+' m/s²':'Saved boost']]);
    field('pickup',state.metric?'Pickup above 16 km/h':'Pickup above 10 mph','Learns from accelerator presses in Experimental Mode.',
          [['off','Off'],['gentle','Gentle'],['brisk','Brisk']]);
    field('matched_lead_prediction','Lead forecast','Choose how the lead vehicle’s motion is estimated.',[[true,'Matched camera'],[false,'Measured motion']]);
    field('improved_stop_and_go','Stop and go','Enhanced stop and go behavior.');
    field('responsive_takeoff','Responsive takeoff','Respond to a moving lead from a stop.');
    field('automatic_traffic_mode','Automatic traffic mode','Switch to traffic behavior at low speeds.');
    field('traffic_mode_entry_time','Traffic entry delay','Time before entering traffic mode.',{min:.5,max:30,step:.5,unit:'s'});
    field('traffic_mode_max_speed_mph','Traffic speed threshold','Upper speed for automatic traffic mode.',{min:5,max:60,step:1,unit:'mph'});
    section('Steering');
    field('steering_mode','Steering mode','Switches the next time cruise MAIN is off.',[['solo','Solo'],['carrot','CarrotPilot'],['apex','Apex']]);
    field('confidence','Lane confidence','Minimum confidence for lane tracking.',{min:60,max:90,step:1,unit:'%'});
    field('smart_saturation_warning','Steering warning','Warn when steering reaches its limit.');
    field('live_steering_delay','Steering delay learning','Estimate steering response during drives.');
    if ('lane_changes' in values) {
      section('Lane changes');
      field('lane_changes','Lane change settings','Use custom settings for signaled lane changes.');
      field('automatic_changes','Automatic lane changes','Start with a signal without a steering nudge.');
      field('change_delay','Lane change delay','Wait before starting an automatic change.',{min:0,max:5,step:.1,unit:'s'});
      field('one_per_signal','One lane change per signal','Require a new signal for another change.');
      field(state.metric?'minimum_kph':'minimum_mph','Minimum lane change speed','Speed required to initiate a lane change.',
            {min:0,max:state.metric?150:99,step:1,unit:state.metric?'km/h':'mph'});
      field(state.metric?'width_m':'width_ft','Minimum lane width','For automatic and repeated changes. Zero disables the width check.',
            {min:0,max:state.metric?5:15,step:.1,unit:state.metric?'m':'ft'});
    }
    section('Speed limits');
    field('speed_limit_controller','Speed Limit Controller','Use detected limits for the cruise target.');
    for (const [key,b] of Object.entries(state.offsets || {}))
      field(key,'Offset · '+b.lower+'–'+b.upper+' '+b.unit,'Added to the posted limit.',{min:-b.limit,max:b.limit,step:1,unit:b.unit});
    section('Display & data');
    field('road_style','Road style','Select Match comma in the phone display options to follow this setting.',
          [['0','Classic'],['1','Rainbow Road'],['2','Rage Road']]);
    field('telemetry','Drive recording','Save local driving traces and cockpit readings.');
    if (previous?.dataset.key) {
      const match=Array.from(root.querySelectorAll('button')).find(b=>b.dataset.key===previous.dataset.key && b.textContent===previous.textContent);
      match?.focus({preventScroll:true});
    }
  }
  return {paint,totals,shadowStatus};
};
