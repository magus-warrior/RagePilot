'use strict';
(() => {
  const button=document.getElementById('device-reboot');
  const status=document.getElementById('power-note');
  const rule='Confirm once, even in Drive. For up to two minutes the comma waits for cruise MAIN off and inactive steering and acceleration, then reboots automatically. Cancel alone leaves MAIN on.';
  button.setAttribute('aria-describedby','power-note');
  status.textContent=rule;
  async function send(body) {
    const response=await fetch('/ragepilot/device-reboot',{
      method:'POST', cache:'no-store', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body)
    });
    const state=await response.json();
    if (!response.ok) throw new Error(state.error || 'Reboot unavailable.');
    return state;
  }
  let waiting=false, timer;
  function display(result) {
    waiting=result.pending && result.model===null;
    button.textContent=waiting?'Cancel pending reboot':'Reboot device';
    status.textContent=result.message || rule;
    if (waiting) timer=setTimeout(poll,1000);
    if (result.state==='rebooting') {
      button.disabled=true;
      status.textContent='Rebooting… The app will disconnect briefly.';
    }
  }
  async function poll() {
    try { display(await send({action:'status'})); }
    catch { status.textContent='Checking reboot status…'; timer=setTimeout(poll,2000); }
  }
  button.onclick=async()=>{
    clearTimeout(timer);
    button.disabled=true;
    try {
      if (waiting) {
        display(await send({action:'cancel'}));
        return;
      }
      status.textContent=rule;
      const {ticket}=await send({action:'review'});
      if (!ticket || !window.confirm('Request a reboot? '+rule+' The app will disconnect briefly.')) return;
      display(await send({confirm:ticket}));
    } catch (e) {
      status.textContent=e instanceof TypeError?'Connection lost. Checking reboot status…':e.message;
      if (waiting || e instanceof TypeError) timer=setTimeout(poll,1500);
    } finally {
      if (!status.textContent.startsWith('Rebooting…')) button.disabled=false;
    }
  };
})();
