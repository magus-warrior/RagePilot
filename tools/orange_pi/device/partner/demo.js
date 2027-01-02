'use strict';

const byId = id => document.getElementById(id);
const run = byId('start');
const statusLine = byId('status');
const live = byId('live');
const context = live.getContext('2d');
const analysisView = apexVision(byId('inset'));
const controller = new AbortController();

function stop() {
  controller.abort();
  analysisView.clear();
}
window.addEventListener('pagehide', stop);
document.addEventListener('visibilitychange', () => {
  if (document.hidden && run.disabled) stop();
});

async function play() {
  run.disabled = true;
  run.textContent = 'Preparing…';
  statusLine.textContent = 'Starting the local detector and decoder…';
  let frames = 0, matches = 0, recovered = 0, session = null;
  let pending = new Uint8Array(0);
  const decoder = new VideoDecoder({
    output(frame) {
      try {
        context.drawImage(frame, 0, 0);
        live.hidden = false;
        analysisView.remember(frame);
        frames += 1;
        byId('frames').textContent = frames;
        byId('progress').value = frames;
        if (frames === 1) {
          run.textContent = 'Playing';
          statusLine.textContent = 'Playing the sample at 20 fps.';
        }
        if (frames === 201) {
          analysisView.clear();
          statusLine.textContent = 'Simulated unplug. Preview continues.';
          byId('empty').textContent = 'Accessory disconnected';
        }
        if (frames === 221) {
          statusLine.textContent = 'Waiting for a new matching frame…';
          byId('empty').textContent = 'Reconnecting…';
        }
      } finally {
        frame.close();
      }
    },
    error: stop,
  });
  try {
    decoder.configure({codec:'avc1.64001f', optimizeForLatency:true});
    const response = await fetch('/stream', {
      method:'POST', headers:{'X-Apex-Demo':'1'}, cache:'no-store', signal:controller.signal,
    });
    if (!response.ok || !response.body) throw Error('Unavailable');
    const reader = response.body.getReader();
    const utf = new TextDecoder('utf-8', {fatal:true});
    while (true) {
      const {value, done} = await reader.read();
      if (done) break;
      const bytes = new Uint8Array(pending.length + value.length);
      bytes.set(pending);
      bytes.set(value, pending.length);
      pending = bytes;
      while (pending.length >= 9) {
        const header = new DataView(pending.buffer, pending.byteOffset, 9);
        const size = header.getUint32(0), id = header.getUint32(4), kind = header.getUint8(8);
        if (!size || size > 4194304 || (kind === 3 && size > 25600)) throw Error('Length');
        if (pending.length < size + 9) break;
        const data = pending.subarray(9, size + 9);
        if (kind === 3) {
          const meta = JSON.parse(utf.decode(data));
          if (!session) session = meta.session;
          if (analysisView.metadata(id, meta)) {
            byId('matches').textContent = ++matches;
            if (meta.session !== session) {
              byId('recovered').textContent = ++recovered;
              if (recovered === 1) {
                statusLine.textContent = 'Reconnected. Matching new observations.';
                byId('empty').textContent = 'Waiting for observations';
              }
            }
          }
        } else if (kind === 0 || kind === 1) {
          if (decoder.decodeQueueSize > 10) throw Error('Decoder backlog');
          decoder.decode(new EncodedVideoChunk({timestamp:id, type:kind ? 'key' : 'delta', data}));
        } else throw Error('Unknown demo record');
        pending = pending.subarray(size + 9);
      }
    }
    await decoder.flush();
    if (pending.length || frames !== 400 || !matches || !recovered) throw Error('Incomplete');
    statusLine.textContent = 'Replay passed. Preview continued and observations returned.';
    run.textContent = 'Complete';
  } finally {
    if (decoder.state !== 'closed') decoder.close();
    analysisView.clear();
    context.clearRect(0, 0, 526, 330);
    live.hidden = true;
    byId('empty').textContent = 'Observations cleared';
  }
}

if (!('VideoDecoder' in window) || !window.isSecureContext) {
  run.disabled = true;
  statusLine.textContent = 'Open the loopback address in a browser with WebCodecs and H.264 support.';
} else {
  run.addEventListener('click', () => play().catch(() => {
    stop();
    run.textContent = 'Stopped';
    statusLine.textContent = 'Incomplete replay. Restart the demo on the Pi and keep this tab visible.';
  }), {once:true});
}
