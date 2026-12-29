// Runs arm.html's inline script under a minimal DOM stub.
//
// Why this exists: `node --check` only parses. It cannot catch a runtime
// error, and a single throw at top level takes the whole page down —
// connect() never runs and nothing ever renders, so the symptom is a blank
// screen with a "disconnected" badge rather than anything pointing at the
// cause.
//
// That is not hypothetical. FINGER_PITCH was once declared with `let` further
// down the file than the render loop that reads it; the loop's IIFE calls
// draw() immediately, hit the temporal dead zone, and killed the page. It
// shipped because nobody had opened a browser, and every automated check
// passed.
//
// These tests are deliberately shallow — they prove the script *runs*, not
// that it looks right. Layout and visual correctness still need a human.
const test = require('node:test');
const assert = require('node:assert');
const fs = require('node:fs');
const vm = require('node:vm');
const path = require('node:path');

const HTML = path.join(__dirname, '..', 'arm.html');
const MODULES = ['geometry.js', 'fk.js', 'registration.js', 'demo.js'];

function loadPage({ frames = 3 } = {}) {
  const html = fs.readFileSync(HTML, 'utf8');
  const inline = [...html.matchAll(/<script>([\s\S]*?)<\/script>/g)].map(m => m[1]).join('\n');
  const ids = new Set([...html.matchAll(/id="([^"]+)"/g)].map(m => m[1]));

  // Mirror the real defaults: a browser reports a control's HTML value, and
  // a <select> reports its first option. Faking these as "0" produces bogus
  // failures (FWD_MATRIX["0"] is undefined) that look like page bugs.
  const defs = {};
  for (const m of html.matchAll(/<input[^>]*id="([^"]+)"[^>]*value="([^"]*)"/g)) defs[m[1]] = m[2];
  const firstOpt = html.match(/<select id="uFwd">\s*<option value="([^"]+)"/);
  if (firstOpt) defs.uFwd = firstOpt[1];

  const ctx2d = new Proxy({}, { get: () => () => {} });
  const mk = id => ({
    id, style: {}, checked: false, disabled: false,
    value: defs[id] !== undefined ? defs[id] : '0',
    textContent: '', innerHTML: '', className: '', onclick: null,
    addEventListener() {}, appendChild() {}, getContext: () => ctx2d,
    clientWidth: 900, clientHeight: 600, width: 900, height: 600,
  });
  const made = {};
  let drawn = 0;

  const sandbox = {
    console,
    document: {
      getElementById: id => (ids.has(id) ? (made[id] || (made[id] = mk(id))) : null),
      createElement: () => mk('new'),
      body: mk('body'),
    },
    addEventListener() {},
    localStorage: { getItem: () => null, setItem() {}, removeItem() {} },
    performance: { now: () => 0 },
    requestAnimationFrame: fn => { if (drawn++ < frames) fn(); return 0; },
    setInterval: () => 0, setTimeout: () => 0,
    WebSocket: function () {},
    AudioContext: function () {
      return {
        state: 'running', currentTime: 0, destination: {},
        createOscillator: () => ({ connect() {}, start() {}, stop() {}, frequency: {} }),
        createGain: () => ({ connect() {}, gain: {
          setValueAtTime() {}, linearRampToValueAtTime() {}, exponentialRampToValueAtTime() {} } }),
      };
    },
    URLSearchParams, location: { search: '' },
    Blob: function () {}, URL: { createObjectURL: () => '', revokeObjectURL() {} },
    Math, JSON, Date, Number, Array, Object, String, isNaN, parseFloat, parseInt,
  };
  sandbox.self = sandbox; sandbox.window = sandbox; sandbox.globalThis = sandbox;

  const ctx = vm.createContext(sandbox);
  for (const f of MODULES) {
    vm.runInContext(fs.readFileSync(path.join(__dirname, '..', f), 'utf8'), ctx, { filename: f });
  }
  vm.runInContext(inline, ctx, { filename: 'inline' });
  return { ctx, drawn: () => drawn };
}

test('the page script runs to completion without throwing', () => {
  // A throw anywhere at top level stops connect() and the render loop, which
  // is indistinguishable from "the board is unplugged" when you look at it.
  assert.doesNotThrow(() => loadPage());
});

test('draw() survives repeated frames', () => {
  const page = loadPage({ frames: 5 });
  assert.ok(page.drawn() > 1, `render loop ran ${page.drawn()} times`);
});

test('update() accepts a live three-IMU packet', () => {
  const { ctx } = loadPage();
  const packet = {
    qw: 1, qi: 0, qj: 0, qk: 0,
    roll: 1, pitch: 2, yaw: 3,
    hr: 4, hp: 5, hy: 6,
    bno: 1, mpu: 1, bmi: 1, bhz: 197,
  };
  assert.doesNotThrow(() =>
    vm.runInContext('update(' + JSON.stringify(packet) + ')', ctx));
});

test('a tap packet is handled end to end', () => {
  // onTap is only reachable from a real piezo edge, so nothing else here
  // exercises it. Before calibration completes a tap must feed the corner
  // capture; after it, the trial log.
  const { ctx } = loadPage();
  const tap = { qw: 1, qi: 0, qj: 0, qk: 0, roll: 0, pitch: 0, yaw: 0,
                hr: 0, hp: 0, hy: 0, tap: 1, vel: 90,
                bno: 1, mpu: 1, bmi: 1, bhz: 197 };
  assert.doesNotThrow(() => vm.runInContext('update(' + JSON.stringify(tap) + ')', ctx));
  assert.strictEqual(vm.runInContext('calState.next', ctx), 1,
    'a tap before calibration is complete should capture a corner');
});

test('logTrial records an error vector in sheet-local mm', () => {
  const { ctx } = loadPage();
  // Finish calibration so taps route to the trial log instead of capture.
  vm.runInContext('calState.next=4;', ctx);
  vm.runInContext("$('intended').value='C4'; logTrial(90);", ctx);
  assert.strictEqual(vm.runInContext('trials.length', ctx), 1);
  const row = vm.runInContext('JSON.parse(JSON.stringify(trials[0]))', ctx);
  assert.strictEqual(row.intended, 'C4');
  assert.strictEqual(row.vel, 90);
  for (const k of ['u', 'v', 'du', 'dv', 'wx', 'wy', 'wz']) {
    assert.ok(Number.isFinite(row[k]), `${k} should be a finite number, got ${row[k]}`);
  }
});

test('update() tolerates a packet with the hand fields missing', () => {
  // Older firmware, or a BMI323 that failed to init, sends no hr/hp/hy.
  // The page must not throw — it should just leave the hand at zero.
  const { ctx } = loadPage();
  const packet = { qw: 1, qi: 0, qj: 0, qk: 0, roll: 0, pitch: 0, yaw: 0,
                   bno: 1, mpu: 1, bhz: 100 };
  assert.doesNotThrow(() =>
    vm.runInContext('update(' + JSON.stringify(packet) + ')', ctx));
});
