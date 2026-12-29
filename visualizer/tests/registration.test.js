const test = require('node:test');
const assert = require('node:assert');
const R = require('../registration.js');
const G = require('../geometry.js');

const close = (a, b, tol = 1e-4) =>
  assert.ok(Math.abs(a - b) <= tol, `expected ${a} ~= ${b}`);

// Forward model the fit is expected to invert: sheet (u,v) -> world, with
// u along world Z, v along world X, rotated by yaw about world Y.
function place(sheet, yaw, x, y, z, scale = 1) {
  const c = Math.cos(yaw), s = Math.sin(yaw);
  return sheet.map(p => [
    x + scale * (p.v * c + p.u * s),
    y,
    z + scale * (-p.v * s + p.u * c),
  ]);
}

const SHEET = G.CORNERS.map(c => ({ u: c.u, v: c.v }));

test('recovers an identity placement', () => {
  const f = R.fitYawTranslation(place(SHEET, 0, 400, -250, -80), SHEET);
  close(f.yaw, 0);
  close(f.x, 400);
  close(f.y, -250);
  close(f.z, -80);
  close(f.rms, 0);
});

test('recovers a rotated and translated placement', () => {
  const yaw = 20 * Math.PI / 180;
  const f = R.fitYawTranslation(place(SHEET, yaw, 380, -240, 55), SHEET);
  close(f.yaw, yaw);
  close(f.x, 380);
  close(f.y, -240);
  close(f.z, 55);
  close(f.rms, 0);
});

test('recovers a negative yaw without wrapping the wrong way', () => {
  const yaw = -47 * Math.PI / 180;
  const f = R.fitYawTranslation(place(SHEET, yaw, 400, -250, 0), SHEET);
  close(f.yaw, yaw);
});

test('reports optimal scale without applying it', () => {
  const f = R.fitYawTranslation(place(SHEET, 0, 400, -250, 0, 1.05), SHEET);
  close(f.optimalScale, 1.05, 1e-3);
  // Translation is still solved at scale 1, so a scale error shows up as
  // residual rather than being silently absorbed.
  // Bounded on both sides, not just `> 1`. A lower bound alone would still pass
  // if the scale/residual relationship broke badly, as long as the number stayed
  // above 1. A 5% scale error over this sheet works out to ~6.7mm RMS.
  assert.ok(f.rms > 6 && f.rms < 8, `expected ~6.7mm residual, got ${f.rms}`);
});

test('a perturbed capture raises the residual', () => {
  const pts = place(SHEET, 0, 400, -250, 0);
  pts[2][2] += 10;
  const f = R.fitYawTranslation(pts, SHEET);
  assert.ok(f.rms > 2 && f.rms < 8, `unexpected rms ${f.rms}`);
});

test('out-of-plane spread is reported, never fitted', () => {
  const pts = place(SHEET, 0, 400, -250, 0);
  pts[1][1] += 12;
  const f = R.fitYawTranslation(pts, SHEET);
  close(f.outOfPlane, 12);
  close(f.yaw, 0); // a tilted capture must not invent a yaw
});

test('rejects fewer than three points', () => {
  assert.throws(() => R.fitYawTranslation(
    [[0, 0, 0], [1, 0, 0]], SHEET.slice(0, 2)), /at least 3/);
});
