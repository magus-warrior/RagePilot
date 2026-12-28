const assert = require('node:assert/strict');
global.window = {};
global.document = {querySelector: () => null};
global.devicePixelRatio = 1;
require('../../selfdrive/frogpilot/fleetmanager/static/road-renderer.js');
const dots = [];
const gradient = {addColorStop() {}};
const ctx = new Proxy({
  createLinearGradient: () => gradient, createRadialGradient: () => gradient,
  arc(x,y,r) { this.circle = [x,y,r]; },
  beginPath() { this.circle = null; },
  fill() { if (this.circle && this.fillStyle === '#ff45d4') dots.push(this.circle); },
}, {get: (obj,key) => obj[key] ?? (() => {})});
const scene = window.roadRenderer({clientWidth: 360,clientHeight: 360,getContext: () => ctx});
const d = window.roadRenderer.demoSample(0);
d.road.pose = [0,0,0,1.25];
for (const y of [null,NaN,-1,0,1]) {
  d.road.steering_preview = y === null ? null : [15,y,0];
  scene.overlay(d,1928,1208);
  scene.draw(d,.05);
  assert.equal(dots.length,Number.isFinite(y) ? 2 : 0);
  if (dots.length) {
    const [camera,road] = dots.splice(0);
    assert.ok(Math.abs(camera[0] - (964+2648*y/15)) < .001);
    assert.ok(Math.abs(camera[1] - (604+2648*1.25/15)) < .001);
    assert.ok(Math.abs(road[0] - (320+660*y/27.7)) < .001);
  }
}
