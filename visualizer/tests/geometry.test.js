const test = require('node:test');
const assert = require('node:assert');
const G = require('../geometry.js');

const close = (a, b, tol = 1e-6) =>
  assert.ok(Math.abs(a - b) <= tol, `expected ${a} ~= ${b}`);

test('octave spans 164mm across 7 white key pitches', () => {
  close(G.OCTAVE_SPAN, 164);
  close(G.WHITE_PITCH * 7, 164);
});

test('eight white keys, C4 through C5, laid end to end', () => {
  const w = G.whiteKeys();
  assert.strictEqual(w.length, 8);
  assert.deepStrictEqual(w.map(k => k.id),
    ['C4', 'D4', 'E4', 'F4', 'G4', 'A4', 'B4', 'C5']);
  close(w[0].u0, 0);
  close(w[7].u1, 164 + G.WHITE_PITCH);
  for (let i = 1; i < w.length; i++) close(w[i].u0, w[i - 1].u1);
});

test('white keys are 150mm deep from the front edge', () => {
  for (const k of G.whiteKeys()) {
    close(k.v0, 0);
    close(k.v1, 150);
  }
});

test('five black keys, none between E-F or B-C', () => {
  const b = G.blackKeys();
  assert.strictEqual(b.length, 5);
  assert.deepStrictEqual(b.map(k => k.id),
    ['C#4', 'D#4', 'F#4', 'G#4', 'A#4']);
});

test('black keys are 95mm long, 10mm wide, set back from the front edge', () => {
  for (const k of G.blackKeys()) {
    close(k.u1 - k.u0, 10);
    close(k.v1 - k.v0, 95);
    close(k.v1, 150);
  }
});

test('four corner dots, numbered 1-4, clear of the drawn key extent', () => {
  assert.deepStrictEqual(G.CORNERS.map(c => c.id), [1, 2, 3, 4]);
  const keys = G.whiteKeys();
  const right = keys[keys.length - 1].u1;   // C5's right edge, 187.4286
  const expect = [
    { u: -10, v: -10 },
    { u: right + 10, v: -10 },
    { u: right + 10, v: 160 },
    { u: -10, v: 160 },
  ];
  G.CORNERS.forEach((c, i) => { close(c.u, expect[i].u); close(c.v, expect[i].v); });
});

test('corner rectangle clears every key by the full margin on all four sides', () => {
  // The bug this guards: deriving the right margin from OCTAVE_SPAN (164)
  // rather than the drawn extent (187.43) leaves the C5 key sticking out past
  // dots 2 and 3. Testing whiteKeyAt() at the dots does NOT catch this — every
  // dot has v outside the key depth, so the hit test returns null regardless
  // of u. The real invariant is containment of the key rectangle.
  const us = G.CORNERS.map(c => c.u), vs = G.CORNERS.map(c => c.v);
  const uMin = Math.min(...us) + G.CORNER_MARGIN;
  const uMax = Math.max(...us) - G.CORNER_MARGIN;
  const vMin = Math.min(...vs) + G.CORNER_MARGIN;
  const vMax = Math.max(...vs) - G.CORNER_MARGIN;
  const EPS = 1e-9;
  for (const k of G.whiteKeys().concat(G.blackKeys())) {
    assert.ok(k.u0 >= uMin - EPS, `${k.id} starts left of the margin`);
    assert.ok(k.u1 <= uMax + EPS, `${k.id} extends past the right margin`);
    assert.ok(k.v0 >= vMin - EPS, `${k.id} starts in front of the margin`);
    assert.ok(k.v1 <= vMax + EPS, `${k.id} extends past the back margin`);
  }
});

test('whiteKeyAt maps sheet coordinates to the key under them', () => {
  assert.strictEqual(G.whiteKeyAt(1, 75), 'C4');
  assert.strictEqual(G.whiteKeyAt(G.WHITE_PITCH * 1.5, 75), 'D4');
  assert.strictEqual(G.whiteKeyAt(163, 75), 'B4');
  assert.strictEqual(G.whiteKeyAt(170, 75), 'C5');
});

test('whiteKeyAt returns null outside the key area', () => {
  assert.strictEqual(G.whiteKeyAt(-5, 75), null);
  assert.strictEqual(G.whiteKeyAt(75, -5), null);
  assert.strictEqual(G.whiteKeyAt(75, 160), null);
  assert.strictEqual(G.whiteKeyAt(200, 75), null);
});

test('keyCenter returns the middle of the named white key', () => {
  const c = G.keyCenter('C4');
  close(c.u, G.WHITE_PITCH / 2);
  close(c.v, 75);
});
