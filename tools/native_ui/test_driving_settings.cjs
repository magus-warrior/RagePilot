// Settings stay tappable while driving, even between health updates.
const {JSDOM}=require('jsdom'),fs=require('fs'),assert=require('node:assert/strict');
const read=path=>fs.readFileSync('selfdrive/frogpilot/fleetmanager/'+path,'utf8');
const html=read('templates/index.html').replace(/{%.*?%}/g,'');
const wait=ms=>new Promise(resolve=>setTimeout(resolve,ms));
async function run(live) {
  const {window:w}=new JSDOM(html,{url:'https://test.local:8443/#controls',runScripts:'outside-only',pretendToBeVisual:true});
  const el=id=>w.document.getElementById(id), posts=[];
  const values={personality:'0',aggressive_follow:1.2,speed_limit_controller:true};
  const queued={};
  let fresh=true;
  w.matchMedia=()=>({matches:false});
  w.openCruise=()=>{};
  w.driveLibrary=()=>({close(){}});
  w.fetch=async(url,opts)=>{
    if (url.endsWith('/health')) return {ok:true,json:async()=>({fresh,onroad:true,manager:true,started:true})};
    if (!url.endsWith('/controls')) return {ok:true,json:async()=>({})};
    if (opts.body) {
      const body=JSON.parse(opts.body);
      posts.push(body);
      await wait(30);
      if ('speed_limit_controller' in body) Object.assign(queued,body); else Object.assign(values,body);
    }
    return {ok:true,json:async()=>({values:{...values},queued:{...queued},live,writable:false,staging:false,offsets:{},totals:{}})};
  };
  w.eval(read('static/settings.js'));
  w.eval(read('static/cockpit.js'));
  await wait(60);
  const button=label=>[...w.document.querySelectorAll('#switches button')].find(b=>b.getAttribute('aria-label')===label);
  if (!live) {
    // A page newer than the running server keeps the server's own limits.
    assert.ok(button('Driving personality Relaxed').disabled);
    w.close();
    return;
  }
  fresh=false;
  await wait(1100);
  assert.ok(!button('Driving personality Relaxed').disabled);
  for (let i=0;i<5;i++) button('Aggressive following time +').click();
  button('Driving personality Relaxed').click();
  button('Speed Limit Controller On').click();
  await wait(700);
  assert.deepEqual(posts.filter(p=>p.personality),[{personality:'2'}]);
  assert.deepEqual(posts.filter(p=>p.aggressive_follow),[{aggressive_follow:1.25}]);
  assert.deepEqual(posts.filter(p=>'speed_limit_controller' in p),[{speed_limit_controller:false}]);
  assert.match(w.document.querySelector('.waiting small').textContent,/Turns off when you cancel cruise/);
  w.close();
}
(async()=>{ await run(true); await run(false); console.log('Settings while driving passed'); process.exit(0); })();
