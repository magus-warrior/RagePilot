// Run with Node and jsdom. The optional paths accept fetched cockpit HTML and JS.
// Never contact a device from this test.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const {JSDOM} = require('jsdom');
const base = 'selfdrive/frogpilot/fleetmanager/';
const html = fs.readFileSync(process.argv[2] || base+'templates/index.html', 'utf8');
const js = fs.readFileSync(process.argv[3] || base+'static/device-reboot.js', 'utf8');
const {window:w} = new JSDOM(html.slice(html.indexOf('<section id="controls"'), html.indexOf('</section>', html.indexOf('<section id="controls"'))+10), {runScripts:'outside-only', url:'https://device.test:8443/#controls'});
const button = w.document.querySelector('#controls #device-reboot');
const note = w.document.getElementById('power-note');
const calls = [];
w.fetch = async (url, opts) => {
  assert.equal(url, '/ragepilot/device-reboot');
  calls.push(JSON.parse(opts.body));
  return {ok:true, json:async()=>({ticket:'mock', state:'cancelled'})};
};
let prompt, accept = false;
w.confirm = text => { prompt=text; return accept; };
w.eval(js);
(async () => {
  assert.equal(button.disabled, false);
  await button.onclick();
  assert.deepEqual(calls, [{action:'review'}]);
  for (const text of [prompt, note.textContent]) {
    assert.match(text,/in Drive/i);
    assert.match(text,/cruise MAIN off/i);
    assert.match(text,/Cancel alone/i);
    assert.doesNotMatch(text,/park|standstill|wheel speed/i);
  }
  assert.equal(button.disabled, false);
  accept=true;
  await button.onclick();
  assert.deepEqual(calls, [{action:'review'}, {action:'review'}, {confirm:'mock'}]);
  w.close();
  console.log('Device reboot prompt and cancellation passed with mock transport');
})().catch(error=>{console.error(error);process.exitCode=1;w.close();});
