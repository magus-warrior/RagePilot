'use strict';
const get = id => document.getElementById(id);
let csrf = '';
let expires;
let refreshing = false;
let device=null, pending=null, statusTimer, tickTimer, deadline=0;
function message(text='') {
  get('message').textContent = text;
  get('message').hidden = !text;
}
function locked() {
  clearTimeout(expires);
  csrf = '';
  device=null;
  setTrial(null);
  get('join').reset();
  get('passphrase').type='password';
  get('wired').reset();
  resetPlan();
  get('networks').replaceChildren();
  get('saved').replaceChildren();
  get('pair').hidden = false;
  get('home').hidden = get('lock').hidden = true;
  get('code').value = '';
  for (const id of ['wiredDetails','wirelessDetails']) get(id).replaceChildren();
}
async function api(path, data) {
  const options = {cache:'no-store', credentials:'same-origin', signal:AbortSignal.timeout(8000)};
  if (data !== undefined) {
    options.method='POST';
    options.headers={'Content-Type':'application/json','X-Setup-CSRF':csrf};
    options.body=JSON.stringify(data);
  }
  const response = await fetch('/api/'+path,options);
  const value = await response.json();
  if (response.status===401 && path!=='claim') {
    locked();
    return null;
  }
  if (!response.ok) throw new Error(value.error || 'Request failed.');
  return value;
}
function setLink(id,link,copy) {
  const ips=link?.ips || [];
  get(id+'Light').classList.toggle('up',link?.state==='activated' && ips.length>0);
  get(id).textContent=link?.ambiguous ? 'Multiple adapters detected. Choose one locally.' : copy;
  get(id+'IPs').textContent=ips.join(' · ');
}
function render(data) {
  csrf=data.csrf;
  device=data;
  get('home').hidden=get('lock').hidden=false;
  get('pair').hidden=true;
  get('device').textContent=data.hostname;
  get('browser').textContent='You’re connected over '+(data.browser.interface==='wifi'?'Wi-Fi':'Ethernet')+
    ' at '+data.browser.origin+' · https://'+data.name+':8443/';
  const {ethernet:eth,wifi,usb}=data.links;
  const wired = link => !link?.carrier ? 'No cable detected' :
    (link.ips.length?'Cable connected':'Cable connected · Waiting for an IP address');
  setLink('eth',eth,wired(eth));
  get('wiredDetails').textContent=(eth?.method==='auto'?'Automatic IP address (DHCP). ':
    eth?.method==='manual'?'Manual address. ':'')+(!data.changes?'Preview only. The network helper is offline.':
    !data.named?'Use the .local address to make changes.':'Keep Wi-Fi connected as a backup.');
  setLink('wifi',wifi,!wifi?'No Wi-Fi adapter detected. Connect a supported USB Wi-Fi adapter or use Ethernet.':
    !data.radio_enabled?'Wi-Fi is off.':wifi.associated?
    'Associated · '+(wifi.ips.length?'IP address assigned':'Waiting for an IP address'):'Adapter detected · Not connected');
  const radio=wifi && !wifi.ambiguous && data.radio_enabled && data.changes && data.named;
  get('radio').hidden=!radio;
  get('wirelessDetails').textContent=!wifi?'':!data.changes?'The network helper is offline.':
    !data.named?'Use the .local address to join a network.':radio?'Keep Ethernet connected during the test.':'';
  if (radio) listNetworks(false);
  if (data.changes) pollTrial();
  setLink('usb',usb,wired(usb));
  get('receiver').textContent=data.tcp+' · Paired heartbeat unverified';
  get('temperature').textContent=data.temperature===null?'Temperature unavailable':'Peak sensor temperature · '+data.temperature+' °C';
  get('model').textContent='Perception · Offline testing only';
  get('fresh').textContent='Updated '+new Date().toLocaleTimeString()+' · Locks after 10 minutes';
  clearTimeout(expires);
  expires=setTimeout(locked,Math.max(0, data.remaining*1000));
}
async function refresh() {
  if (refreshing) return;
  refreshing=true;
  try {
    const data=await api('status');
    if(data) { render(data); message(); }
  } catch { message('Device unreachable. Check Ethernet and refresh.'); }
  finally { refreshing=false; }
}
get('unlock').addEventListener('submit', async event=>{
  event.preventDefault();
  const button=event.currentTarget.querySelector('button');
  button.disabled=true;
  const code=get('code').value.trim().toLowerCase();
  get('code').value='';
  try { await api('claim',{code}); await refresh(); }
  catch(error) { message(error.message); }
  finally { button.disabled=false; }
});
get('refresh').onclick=refresh;
get('lock').onclick=async()=>{
  try { await api('logout',{}); message(); }
  catch { message('Unable to confirm logout. Close this browser session.'); }
  finally { locked(); }
};
function resetPlan() {
  get('manual').hidden=get('addressMode').value!=='manual';
  get('tryWired').hidden=true;
  get('plan').textContent='';
}
function wiredSettings() {
  const data={kind:'ethernet',mode:get('addressMode').value};
  if (data.mode==='manual') Object.assign(data,{
    ip:get('ip').value.trim(),prefix:Number(get('prefix').value),gateway:get('gateway').value.trim(),
    dns:get('dns').value.trim()?get('dns').value.split(',').map(v=>v.trim()):[]
  });
  return data;
}
function setTrial(change) {
  clearInterval(tickTimer);
  clearTimeout(statusTimer);
  pending=change;
  get('trial').hidden=!change;
  if (!change) return;
  deadline=performance.now()+change.seconds*1000;
  const tick=()=>{
    const remaining=Math.max(0,Math.ceil((deadline-performance.now())/1000));
    get('seconds').textContent=remaining+' s';
    get('keep').disabled=!(change.reachable && remaining>4);
    if (!remaining) {
      setTrial(null);
      message('The test expired. Reconnect using the previous network and refresh.');
    }
  };
  tick();
  if (!pending) return;
  tickTimer=setInterval(tick,250);
  get('trialState').textContent=change.ready?'IP address assigned · '+change.addresses.join(', '):
    change.state==='need-auth'?'Authentication failed. Check the password.':'Waiting for connection and IP address…';
  get('reconnect').textContent=change.reachable?'New address verified. Keep it to finish.':
    'Reconnect to https://'+device.name+':8443/ over the new network. Unconfirmed settings revert automatically.';
  statusTimer=setTimeout(pollTrial,1600);
}
async function pollTrial() {
  const owner=csrf;
  try {
    const data=await api('pending');
    if (!data || owner!==csrf) return;
    if (pending && !data.pending) message('Trial ended. Refresh to check current settings.');
    setTrial(data.pending);
  } catch(error) {
    if (!csrf || owner!==csrf) return;
    message(error.message);
    if (pending) statusTimer=setTimeout(pollTrial,2200);
  }
}
async function startTrial(config) {
  if (pending) return message('Finish the current test first.');
  try {
    const data=await api('changes',config);
    if (!data || !csrf) return;
    message();
    setTrial(data);
    get('trial').scrollIntoView({block:'nearest'});
  } catch(error) {
    message(error.message);
    if (csrf) statusTimer=setTimeout(pollTrial,1800);
  }
}
async function finish(action) {
  if (!pending) return;
  const id=pending.id;
  try {
    const data=await api('changes/'+id+'/'+action,{});
    if (!data) return;
    setTrial(null);
    resetPlan();
    await refresh();
    message(data.kept?'Settings kept.':'Restoring the previous connection.');
  } catch(error) { message(error.message); }
}
get('keep').onclick=()=>finish('confirm');
get('revert').onclick=()=>finish('revert');
get('wired').oninput=resetPlan;
get('wired').onsubmit=async event=>{
  event.preventDefault();
  resetPlan();
  const config=wiredSettings();
  try {
    const data=await api('plan',config);
    if (!data || JSON.stringify(config)!==JSON.stringify(wiredSettings())) return;
    get('plan').textContent='New URL · '+data.url+(config.mode==='auto'?' (address assigned by DHCP)':'');
    get('tryWired').hidden=!(device?.changes && device.named && device.links.wifi?.state==='activated');
    message();
  } catch(error) {get('plan').textContent=error.message;}
};
get('tryWired').onclick=()=>startTrial(wiredSettings());
get('show').onchange=()=>{get('passphrase').type=get('show').checked?'text':'password';};
get('join').onsubmit=event=>{
  event.preventDefault();
  const body={kind:'wifi',ssid:get('ssid').value,security:get('security').value,
    password:get('passphrase').value,hidden:get('hidden').checked,
    remember:get('remember').checked,priority:Number(get('priority').value)};
  get('passphrase').value='';
  get('show').checked=false;
  get('passphrase').type='password';
  startTrial(body);
};
function button(label,action) {
  const b=document.createElement('button');
  b.className='quiet';
  b.textContent=label;
  b.onclick=action;
  return b;
}
async function editSaved(body) {
  try {
    if(await api('saved',body)) await listNetworks(false);
  } catch(error) {message(error.message);}
}
async function listNetworks(scan) {
  const owner=csrf;
  get('scan').disabled=true;
  try {
    const data=scan?await api('scan',{}):await api('networks');
    if (!data || owner!==csrf) return;
    get('networks').replaceChildren();
    for (const ap of data.networks) {
      const method=ap.security==='sae'?'WPA3':ap.security==='wpa-psk'?'WPA2':null;
      const text=ap.ssid+' · '+ap.signal+'% · '+(method||'Unsupported security');
      if (method) get('networks').append(button(text,()=>{
        get('ssid').value=ap.ssid;
        get('security').value=ap.security;
        get('hidden').checked=false;
        get('passphrase').focus();
      }));
      else {
        const p=document.createElement('p');
        p.textContent=text;
        get('networks').append(p);
      }
    }
    get('saved').replaceChildren();
    for (const saved of data.saved) {
      const input=document.createElement('input');
      input.type='number'; input.value=String(saved.priority); input.min='-100'; input.max='100';
      const label=document.createElement('label');
      label.textContent=saved.ssid+' · Priority';
      label.append(input);
      get('saved').append(label,
        button('Update priority',()=>editSaved({id:saved.id,priority:Number(input.value)})),
        button('Reconnect',()=>startTrial({kind:'wifi',saved:saved.id})),
        button('Forget',()=>{if(confirm('Forget '+saved.ssid+'?')) editSaved({id:saved.id,forget:true});}));
    }
    if (!data.saved.length) get('saved').textContent='No saved Apex Vision networks.';
    if (scan) setTimeout(()=>{if(owner===csrf)listNetworks(false);},3000);
  } catch(error) { message(error.message); }
  finally {get('scan').disabled=false;}
}
get('scan').onclick=()=>listNetworks(true);
refresh();
