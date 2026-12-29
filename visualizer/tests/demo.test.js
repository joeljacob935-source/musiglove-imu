const test = require('node:test');
const assert = require('node:assert');
const D = require('../demo.js');
const G = require('../geometry.js');

test('the solved angles put the fingertip on the key, for every white key', () => {
  for (const k of G.whiteKeys()) {
    const want = D.keyPoint(k.id), got = D.fingertip(D.solve(want));
    assert.ok(Math.hypot(...got.map((v, i) => v - want[i])) < 1e-6, k.id);
    const s = D.toSheet(got);
    assert.strictEqual(G.whiteKeyAt(s.u, s.v), k.id);
  }
});

test('ten seconds of the measured drift moves the fingertip off the key', () => {
  const a = D.solve(D.keyPoint('F4'));
  a.hand.heading += D.DRIFT * 10;
  const s = D.toSheet(D.fingertip(a));
  assert.notStrictEqual(G.whiteKeyAt(s.u, s.v), 'F4');
});
