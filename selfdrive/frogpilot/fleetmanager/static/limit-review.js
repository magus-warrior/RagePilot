'use strict';
(() => {
  const panel=document.getElementById('limit-review');
  if (!panel) return;
  const label=panel.querySelector('strong'), buttons=panel.querySelectorAll('button');
  let current, announced, sending, shortReplyUntil=0;
  function show(state) {
    current=state;
    panel.hidden=!state;
    if (!state) { shortReplyUntil=0; return; }
    const waiting=state.mode==='pending';
    panel.dataset.mode=state.mode;
    label.textContent=waiting?'25 mph detected. Apply 25?':'25 mph accepted';
    for (const button of buttons) {
      const choice=button.dataset.choice;
      button.hidden=choice==='offset'?!state.offset:!waiting;
      button.disabled=sending===state.id;
      if (choice==='offset') button.textContent='With offset · '+(25+state.offset)+' mph';
    }
    if (waiting && announced!==state.id && !document.hidden) {
      announced=state.id;
      const question='25 mile per hour limit detected. Apply 25?';
      const ready=()=>{if (current?.id===state.id) shortReplyUntil=performance.now()+8000;};
      if (window.halLimitPrompt?.(question,ready)) return;
      if (document.getElementById('alert-audio')?.getAttribute('aria-pressed')==='true') {
        const voice=window.speechSynthesis?.getVoices().find(v=>v.localService && /^en/i.test(v.lang));
        if (voice && !speechSynthesis.speaking) {
          const speech=new SpeechSynthesisUtterance(question);
          speech.voice=voice;
          speechSynthesis.speak(speech);
        }
      }
    }
  }
  async function answer(choice) {
    const state=current;
    if (!state || sending || document.hidden || (state.mode!=='pending' && choice!=='offset')) return;
    sending=state.id;
    shortReplyUntil=0;
    show(state);
    const controller=new AbortController(), timer=setTimeout(()=>controller.abort(),1800);
    try {
      const res=await fetch('/ragepilot/limit-review',{method:'POST',cache:'no-store',signal:controller.signal,
        headers:{'Content-Type':'application/json'},body:JSON.stringify({id:state.id,choice})});
      if (!res.ok) throw Error();
      if (current?.id===state.id) label.textContent='Response sent';
    } catch {
      if (current?.id===state.id) label.textContent='Response unverified';
    } finally {
      clearTimeout(timer);
      sending=null;
    }
  }
  for (const button of buttons) button.onclick=()=>answer(button.dataset.choice);
  window.answerLimitReview=q=>{
    if (!current || document.hidden) return false;
    const short=performance.now()<shortReplyUntil && current.mode==='pending';
    const words=q.replace(/^hey hall? /,'');
    if (!short && words===q) return false;
    const choice=({'accept 25':'yes','accept twenty five':'yes','reject 25':'no','reject twenty five':'no',
      'apply offset':'offset','use offset':'offset','turn on offset':'offset'})[words] ||
      (short && ({yes:'yes',no:'no','yes with offset':'offset'})[words]);
    if (!['yes','no','offset'].includes(choice) || (choice==='offset' && !current.offset) ||
        (current.mode!=='pending' && choice!=='offset')) return false;
    answer(choice);
    return true;
  };
  window.showLimitReview=show;
  document.addEventListener('visibilitychange',()=>{if (document.hidden) show(null);});
})();
