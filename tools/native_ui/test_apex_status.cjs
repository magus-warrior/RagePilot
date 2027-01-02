const assert=require('node:assert/strict');
const fs=require('node:fs');
const {JSDOM}=require('jsdom');
const read=path=>fs.readFileSync('selfdrive/frogpilot/fleetmanager/'+path,'utf8');
const html=read('templates/index.html').replace(/{%.*?%}/g,'');
const tracking={lateral:true,mode:'apex',apex_active:true,apex_weight:1,apex_age_s:0,left:.9,right:.9};

// Run the actual Drive poller and both status labels on a deterministic clock.
async function testDrive(check) {
  const {window:w}=new JSDOM(html,{url:'https://test.local/',runScripts:'outside-only',pretendToBeVisual:true});
  const el=id=>w.document.getElementById(id);
  let now=0,id=0;
  const timers=new Map(), requests=[];
  w.performance.now=()=>now;
  w.setInterval=()=>0;
  w.setTimeout=(fn,delay)=>{timers.set(++id,{fn,at:now+delay});return id;};
  w.clearTimeout=key=>timers.delete(key);
  w.matchMedia=()=>({matches:false,addEventListener(){}});
  w.cockpitSettings=()=>({});
  w.driveLibrary=()=>({close(){}});
  w.fetch=async url=>{
    if (url==='/ragepilot/health') return new Promise(resolve=>requests.push({sent:now,resolve}));
    return {ok:true,json:async()=>({})};
  };
  function advance(time) {
    assert.ok(time>=now);
    for (;;) {
      const next=[...timers].sort((a,b)=>a[1].at-b[1].at)[0];
      if (!next || next[1].at>time) break;
      now=next[1].at;
      timers.delete(next[0]);
      next[1].fn();
    }
    now=time;
  }
  async function reply(cockpit) {
    assert.equal(requests.length,1);
    requests.shift().resolve({ok:true,json:async()=>({fresh:true,onroad:true,manager:true,started:true,cockpit})});
    await new Promise(resolve=>setImmediate(resolve));
  }
  const status=()=>[el('road').textContent,el('lane-source').textContent,el('road').closest('.scene').dataset.apex];
  try {
    w.eval(read('static/road-hud.js'));
    w.roadView={navigate(){},update(d,onroad,parked,h,metric){w.roadHud.update(d,h,metric);}};
    w.eval(read('static/cockpit.js'));
    await check({advance,reply,requests,status,el,w});
  } finally {w.close();}
}

(async()=>{
  await testDrive(async({reply,advance,status,el})=>{
    advance(80);
    await reply({...tracking,apex_age_s:.1});
    advance(260);
    el('units').click(); // A redraw must not renew the sample.
    advance(399);
    assert.equal(status()[2],'active');
    advance(400);
    assert.deepEqual(status(),['Steering status stale','Status stale','stale']);
    await reply({...tracking,apex_active:false,mode:null,apex_age_s:null});
    assert.deepEqual(status(),['Steering status stale','Status stale','stale']);
  });
  await testDrive(async({reply,advance,status})=>{
    await reply({...tracking,apex_weight:.54});
    assert.deepEqual(status(),['Apex 54%','APEX acquiring','acquiring']);
    advance(180);
    await reply(tracking);
    assert.deepEqual(status(),['Apex active','◆ APEX','active']);
    advance(360);
    await reply({...tracking,apex_active:false,apex_age_s:null,lane_reason:'width_confirming'});
    assert.deepEqual(status(),['Lateral active','Checking width','off']);
    advance(680);
    assert.deepEqual(status(),['Lateral active','Checking width','off']);
    // The reported reason wins over a single weak line.
    const model={...tracking,apex_active:false,apex_age_s:null,steering_source:'model',right:.2};
    await reply({...model,lane_reason:'no_room'});
    assert.deepEqual(status(),['Model steering','Tight lane','off']);
    advance(860);
    await reply({...tracking,apex_side:'left',steering_source:'apex',right:.2});
    assert.deepEqual(status(),['Apex · left line','◆ APEX L','active']);
    advance(1040);
    await reply({lateral:false});
    assert.deepEqual(status(),['Manual steering','Manual','off']);
    advance(1220);
    await reply({lateral:null});
    assert.deepEqual(status(),['Steering unavailable','Unavailable','off']);
    advance(1400);
    await reply({...tracking,apex_age_s:null});
    assert.deepEqual(status(),['Steering status stale','Status stale','stale']);
    advance(2250);
    assert.deepEqual(status(),['No live data','Unavailable','off']);
  });
  for (const latency of [120,150]) {
    await testDrive(async({advance,requests,reply,status})=>{
      // A healthy 5 Hz publisher with delayed replies and a drifting poll phase.
      let previous;
      for (let i=0;i<20;i++) {
        if (i) advance(previous+180);
        assert.equal(requests.length,1);
        const sent=requests[0].sent;
        if (i) assert.ok(sent-previous>=160);
        advance(sent+latency);
        if (i) assert.equal(status()[2],'active');
        await reply({...tracking,apex_age_s:((sent+180)%200)/1000});
        assert.equal(status()[2],'active');
        previous=sent;
      }
    });
  }
  console.log('Apex display, expiration, fallback, unknown data and delayed polling passed');
})();
