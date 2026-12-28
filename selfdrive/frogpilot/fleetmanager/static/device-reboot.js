'use strict';
(() => {
  const button=document.getElementById('device-reboot');
  const status=document.getElementById('power-note');
  const rule='Available in Drive with cruise MAIN off and steering and acceleration control inactive. Cancel alone leaves MAIN on.';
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
  button.onclick=async()=>{
    let restarting=false;
    button.disabled=true;
    status.textContent=rule;
    try {
      const {ticket}=await send({action:'review'});
      if (!ticket || !window.confirm('Reboot this comma now? '+rule+' The app will disconnect briefly.')) return;
      status.textContent='Checking cruise MAIN is off and controls are disengaged…';
      const result=await send({confirm:ticket});
      status.textContent=result.message || 'Reboot requested.';
      if (result.state==='rebooting') {
        restarting=true;
        status.textContent='Rebooting… The app will reconnect when the device is ready.';
        return;
      }
    } catch (e) {
      status.textContent=e instanceof TypeError?'Connection lost. Check the device before retrying.':e.message;
    } finally {
      if (restarting) setTimeout(()=>{button.disabled=false;status.textContent=rule;},30000);
      else button.disabled=false;
    }
  };
})();
